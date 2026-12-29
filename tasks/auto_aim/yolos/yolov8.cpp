#include "yolov8.hpp"

#include <fmt/chrono.h>
#include <omp.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <random>
#include <thread>

#include "tasks/auto_aim/classifier.hpp"
#include "tools/img_tools.hpp"
#include "tools/infer_backend.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
YOLOV8::YOLOV8(const std::string & config_path, bool debug)
: classifier_(config_path), detector_(config_path), debug_(debug)
{
  auto yaml = YAML::LoadFile(config_path);

  model_path_ = yaml["yolov8_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();
  binary_threshold_ = yaml["threshold"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  if (yaml["score_threshold"]) {
    const float score = yaml["score_threshold"].as<float>();
    if (std::isfinite(score) && score > 0.05f && score < 0.99f) score_threshold_ = score;
  }
  int x = 0, y = 0, width = 0, height = 0;
  x = yaml["roi"]["x"].as<int>();
  y = yaml["roi"]["y"].as<int>();
  width = yaml["roi"]["width"].as<int>();
  height = yaml["roi"]["height"].as<int>();
  use_roi_ = yaml["use_roi"].as<bool>();
  roi_ = cv::Rect(x, y, width, height);
  offset_ = cv::Point2f(x, y);

  save_path_ = "imgs";
  std::filesystem::create_directory(save_path_);

  // Optional override for models that do not use the default 2 classes.
  if (yaml["class_num"]) class_num_ = yaml["class_num"].as<int>();

  letterbox_input_ = cv::Mat::zeros(416, 416, CV_8UC3);
  row_ptr_.resize(4 + class_num_ + 8);

  if (tools::is_onnx_model(model_path_)) {
    // ONNX -> OpenCV DNN (CUDA when device: GPU and ENABLE_CUDA_DNN is on)
    net_ = cv::dnn::readNetFromONNX(model_path_);
    tools::configure_dnn_backend(net_, device_);
  } else {
    use_openvino_ = true;
#ifdef SPVISION_WITH_OPENVINO
    auto model = core_.read_model(model_path_);
    ov::preprocess::PrePostProcessor ppp(model);
    auto & input = ppp.input();

    input.tensor()
      .set_element_type(ov::element::u8)
      .set_shape({1, 416, 416, 3})
      .set_layout("NHWC")
      .set_color_format(ov::preprocess::ColorFormat::BGR);

    input.model().set_layout("NCHW");

    input.preprocess()
      .convert_element_type(ov::element::f32)
      .convert_color(ov::preprocess::ColorFormat::RGB)
      .scale(255.0);

    model = ppp.build();
    const int openvino_num_threads = yaml["openvino_num_threads"].as<int>(0);
    ov::AnyMap compile_props;
    compile_props[ov::hint::performance_mode.name()] = ov::hint::PerformanceMode::LATENCY;
    compile_props[ov::hint::execution_mode.name()] = ov::hint::ExecutionMode::PERFORMANCE;
    if (device_ == "CPU" || device_ == "cpu") {
      compile_props[ov::streams::num.name()] = ov::streams::Num(1);
      int num_threads = openvino_num_threads;
      if (num_threads <= 0 && std::thread::hardware_concurrency() > 8) {
        num_threads = 6;
      }
      if (num_threads > 0) {
        compile_props[ov::inference_num_threads.name()] = num_threads;
      }
    }
    compiled_model_ = core_.compile_model(model, device_, compile_props);
    infer_request_ = compiled_model_.create_infer_request();
#else
    throw std::runtime_error(
      "OpenVINO backend is disabled at build time; provide an .onnx model for CUDA DNN (got: " +
      model_path_ + ")");
#endif
  }
  profiler_.context("YOLOV8", use_openvino_ ? "OpenVINO / " + device_
    : "OpenCV DNN / requested " + device_);
}

std::vector<InferenceGraph> YOLOV8::inference_graphs()
{
  return {
    {"detector", use_openvino_ ? "" : net_.dump(),
      use_openvino_ ? "OpenVINO; OpenCV execution graph is unavailable."
        : "OpenCV detector graph after real inference."},
    {"number_classifier", classifier_.inference_graph(),
      "32x32 grayscale tiny_resnet, OpenCV DNN default CPU backend. Called per valid "
      "candidate; an empty graph means it has not received a usable crop during this run."}};
}

std::list<Armor> YOLOV8::detect(const cv::Mat & raw_img, int frame_count)
{
  if (raw_img.empty()) {
    tools::logger()->warn("Empty img!, camera drop!");
    return std::list<Armor>();
  }

  cv::Mat bgr_img;
  if (use_roi_) {
    if (roi_.width == -1) {  // -1 表示该维度不裁切
      roi_.width = raw_img.cols;
    }
    if (roi_.height == -1) {  // -1 表示该维度不裁切
      roi_.height = raw_img.rows;
    }
    bgr_img = raw_img(roi_);
  } else {
    bgr_img = raw_img;
  }

  auto x_scale = static_cast<double>(416) / bgr_img.rows;
  auto y_scale = static_cast<double>(416) / bgr_img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(bgr_img.rows * scale);
  auto w = static_cast<int>(bgr_img.cols * scale);

  profiler_.mark(DetectStage::roi);
  if (w != last_resize_w_ || h != last_resize_h_) {
    letterbox_input_.setTo(cv::Scalar::all(0));
    last_resize_w_ = w;
    last_resize_h_ = h;
  }
  cv::resize(bgr_img, letterbox_input_(cv::Rect(0, 0, w, h)), {w, h});
  profiler_.mark(DetectStage::resize);

  cv::Mat output;
  if (use_openvino_) {
#ifdef SPVISION_WITH_OPENVINO
    ov::Tensor input_tensor(ov::element::u8, {1, 416, 416, 3}, letterbox_input_.data);
    profiler_.mark(DetectStage::pack);
    infer_request_.set_input_tensor(input_tensor);
    profiler_.mark(DetectStage::bind);
    infer_request_.infer();
    profiler_.mark(DetectStage::forward);

    auto output_tensor = infer_request_.get_output_tensor();
    auto output_shape = output_tensor.get_shape();
    output = cv::Mat(output_shape[1], output_shape[2], CV_32F, output_tensor.data<float>());
    profiler_.mark(DetectStage::output);
#endif
  } else {
    cv::Mat blob = cv::dnn::blobFromImage(
      letterbox_input_, 1.0 / 255.0, cv::Size(), cv::Scalar(), true);
    profiler_.mark(DetectStage::pack);
    net_.setInput(blob);
    profiler_.mark(DetectStage::bind);
    cv::Mat out = net_.forward();
    profiler_.mark(DetectStage::forward);
    output = out.reshape(1, out.size[1]);
    profiler_.mark(DetectStage::output);
  }

  return parse(scale, output, raw_img, frame_count);
}

std::list<Armor> YOLOV8::parse(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  const int keypoint_start = 4 + class_num_;
  for (int c = 0; c < keypoint_start + 8; ++c) row_ptr_[c] = output.ptr<float>(c);
  profiler_.mark(DetectStage::layout);

  std::vector<int> ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<std::vector<cv::Point2f>> armors_key_points;
  for (int j = 0; j < output.cols; ++j) {
    int best_class = 0;
    float score = row_ptr_[4][j];
    for (int c = 5; c < keypoint_start; ++c) {
      const float value = row_ptr_[c][j];
      if (value > score) {
        score = value;
        best_class = c - 4;
      }
    }
    if (score < score_threshold_) continue;

    const float x = row_ptr_[0][j], y = row_ptr_[1][j];
    const float w = row_ptr_[2][j], h = row_ptr_[3][j];
    const int left = static_cast<int>((x - 0.5 * w) / scale);
    const int top = static_cast<int>((y - 0.5 * h) / scale);
    const int width = static_cast<int>(w / scale);
    const int height = static_cast<int>(h / scale);

    armors_key_points.emplace_back(4);
    auto & points = armors_key_points.back();
    for (int i = 0; i < 4; ++i) {
      const int c = keypoint_start + 2 * i;
      points[i].x = row_ptr_[c][j] / scale;
      points[i].y = row_ptr_[c + 1][j] / scale;
    }
    ids.emplace_back(best_class);
    confidences.emplace_back(score);
    boxes.emplace_back(left, top, width, height);
  }

  profiler_.mark(DetectStage::decode);
  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);
  profiler_.mark(DetectStage::nms);
  profiler_.candidates(output.cols, static_cast<int>(boxes.size()), static_cast<int>(indices.size()));

  std::list<Armor> armors;
  for (const auto & i : indices) {
    sort_keypoints(armors_key_points[i]);
    if (use_roi_) {
      armors.emplace_back(ids[i], confidences[i], boxes[i], armors_key_points[i], offset_);
    } else {
      armors.emplace_back(ids[i], confidences[i], boxes[i], armors_key_points[i]);
    }
  }

  profiler_.mark(DetectStage::construct);
  for (auto it = armors.begin(); it != armors.end();) {
    it->pattern = get_pattern(bgr_img, *it);
    profiler_.mark(DetectStage::pattern);
    classifier_.classify(*it);
    profiler_.mark(DetectStage::classify);

    if (!check_name(*it)) {
      it = armors.erase(it);
      profiler_.mark(DetectStage::filter);
      continue;
    }

    it->type = get_type(*it);
    if (!check_type(*it)) {
      it = armors.erase(it);
      profiler_.mark(DetectStage::filter);
      continue;
    }

    it->center_norm = get_center_norm(bgr_img, it->center);
    ++it;
    profiler_.mark(DetectStage::filter);
  }

  profiler_.mark(DetectStage::filter);
  if (debug_) {
    draw_detections(bgr_img, armors, frame_count);
    profiler_.mark(DetectStage::debug_draw);
  }

  return armors;
}

bool YOLOV8::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于分类器的迭代
  // if (name_ok && !confidence_ok) save(armor);

  return name_ok && confidence_ok;
}

bool YOLOV8::check_type(const Armor & armor) const
{
  auto name_ok = (armor.type == ArmorType::small)
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
                      armor.name != ArmorName::outpost);

  // 保存异常的图案，用于分类器的迭代
  // if (!name_ok) save(armor);

  return name_ok;
}

ArmorType YOLOV8::get_type(const Armor & armor)
{
  // 英雄、基地只能是大装甲板
  if (armor.name == ArmorName::one || armor.name == ArmorName::base) {
    return ArmorType::big;
  }

  // 工程、哨兵、前哨站只能是小装甲板
  if (
    armor.name == ArmorName::two || armor.name == ArmorName::sentry ||
    armor.name == ArmorName::outpost) {
    return ArmorType::small;
  }

  // 步兵假设为小装甲板
  return ArmorType::small;
}

cv::Point2f YOLOV8::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

cv::Mat YOLOV8::get_pattern(const cv::Mat & bgr_img, const Armor & armor) const
{
  // 延长灯条获得装甲板角点
  // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
  auto tl = (armor.points[0] + armor.points[3]) / 2 - (armor.points[3] - armor.points[0]) * 1.125;
  auto bl = (armor.points[0] + armor.points[3]) / 2 + (armor.points[3] - armor.points[0]) * 1.125;
  auto tr = (armor.points[2] + armor.points[1]) / 2 - (armor.points[2] - armor.points[1]) * 1.125;
  auto br = (armor.points[2] + armor.points[1]) / 2 + (armor.points[2] - armor.points[1]) * 1.125;

  auto roi_left = std::max<int>(std::min(tl.x, bl.x), 0);
  auto roi_top = std::max<int>(std::min(tl.y, tr.y), 0);
  auto roi_right = std::min<int>(std::max(tr.x, br.x), bgr_img.cols);
  auto roi_bottom = std::min<int>(std::max(bl.y, br.y), bgr_img.rows);
  auto roi_tl = cv::Point(roi_left, roi_top);
  auto roi_br = cv::Point(roi_right, roi_bottom);
  auto roi = cv::Rect(roi_tl, roi_br);

  // 检查ROI是否有效
  if (roi_left < 0 || roi_top < 0 || roi_right <= roi_left || roi_bottom <= roi_top) {
    // std::cerr << "Invalid ROI: " << roi << std::endl;
    return cv::Mat();  // 返回一个空的Mat对象
  }

  // 检查ROI是否超出图像边界
  if (roi_right > bgr_img.cols || roi_bottom > bgr_img.rows) {
    // std::cerr << "ROI out of image bounds: " << roi << " Image size: " << bgr_img.size()
    //           << std::endl;
    return cv::Mat();  // 返回一个空的Mat对象
  }

  return bgr_img(roi);
}

void YOLOV8::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  auto img_path = fmt::format("{}/{}_{}.jpg", save_path_, ARMOR_NAMES.at(armor.name), file_name);
  cv::imwrite(img_path, armor.pattern);
}

void YOLOV8::draw_detections(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const
{
  auto detection = img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});
  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {} {}", armor.confidence, ARMOR_NAMES[armor.name], ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.center, {0, 255, 0});
  }

  if (use_roi_) {
    cv::Scalar green(0, 255, 0);
    cv::rectangle(detection, roi_, green, 2);
  }
  cv::resize(detection, detection, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
  cv::imshow("detection", detection);
}

void YOLOV8::sort_keypoints(std::vector<cv::Point2f> & keypoints)
{
  if (keypoints.size() != 4) {
    std::cout << "beyond 4!!" << std::endl;
    return;
  }

  std::sort(keypoints.begin(), keypoints.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.y < b.y;
  });

  std::vector<cv::Point2f> top_points = {keypoints[0], keypoints[1]};
  std::vector<cv::Point2f> bottom_points = {keypoints[2], keypoints[3]};

  std::sort(top_points.begin(), top_points.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.x < b.x;
  });

  std::sort(
    bottom_points.begin(), bottom_points.end(),
    [](const cv::Point2f & a, const cv::Point2f & b) { return a.x < b.x; });

  keypoints[0] = top_points[0];     // top-left
  keypoints[1] = top_points[1];     // top-right
  keypoints[2] = bottom_points[1];  // bottom-right
  keypoints[3] = bottom_points[0];  // bottom-left
}

std::list<Armor> YOLOV8::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return parse(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim
