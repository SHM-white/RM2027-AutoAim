#include "yolov5.hpp"

#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <thread>

#include "tools/img_tools.hpp"
#include "tools/infer_backend.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
YOLOV5::YOLOV5(const std::string & config_path, bool debug)
: debug_(debug), detector_(config_path, false)
{
  auto yaml = YAML::LoadFile(config_path);

  model_path_ = yaml["yolov5_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();
  binary_threshold_ = yaml["threshold"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  int x = 0, y = 0, width = 0, height = 0;
  x = yaml["roi"]["x"].as<int>();
  y = yaml["roi"]["y"].as<int>();
  width = yaml["roi"]["width"].as<int>();
  height = yaml["roi"]["height"].as<int>();
  use_roi_ = yaml["use_roi"].as<bool>();
  use_traditional_ = yaml["use_traditional"].as<bool>();
  roi_ = cv::Rect(x, y, width, height);
  offset_ = cv::Point2f(x, y);

  save_path_ = "imgs";
  std::filesystem::create_directory(save_path_);

  letterbox_input_ = cv::Mat::zeros(640, 640, CV_8UC3);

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
      .set_shape({1, 640, 640, 3})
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
  profiler_.context("YOLOV5", use_openvino_ ? "OpenVINO / " + device_
    : "OpenCV DNN / requested " + device_);
}

std::vector<InferenceGraph> YOLOV5::inference_graphs()
{
  return {{"detector", use_openvino_ ? "" : net_.dump(),
    use_openvino_ ? "OpenVINO; OpenCV execution graph is unavailable."
      : "OpenCV graph after real inference. Number classes come from the detection head; "
        "optional traditional corner refinement runs on CPU."}};
}

std::list<Armor> YOLOV5::detect(const cv::Mat & raw_img, int frame_count)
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

  auto x_scale = static_cast<double>(640) / bgr_img.rows;
  auto y_scale = static_cast<double>(640) / bgr_img.cols;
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
    ov::Tensor input_tensor(ov::element::u8, {1, 640, 640, 3}, letterbox_input_.data);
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

std::list<Armor> YOLOV5::parse(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  const float logit_thresh = std::log(score_threshold_ / (1.0f - score_threshold_));
  const float inv_scale = static_cast<float>(1.0 / scale);
  std::vector<int> color_ids, num_ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<std::vector<cv::Point2f>> armors_key_points;
  for (int r = 0; r < output.rows; ++r) {
    const float * row = output.ptr<float>(r);
    if (row[8] < logit_thresh) continue;

    const float score = sigmoid(row[8]);
    int _color_id = 0, _class_id = 0;
    for (int i = 1; i < 4; ++i) {
      if (row[9 + i] > row[9 + _color_id]) _color_id = i;
    }
    for (int i = 1; i < 9; ++i) {
      if (row[13 + i] > row[13 + _class_id]) _class_id = i;
    }

    // TL, BL, BR, TR -> TL, TR, BR, BL
    armors_key_points.push_back({
      {row[0] * inv_scale, row[1] * inv_scale},
      {row[6] * inv_scale, row[7] * inv_scale},
      {row[4] * inv_scale, row[5] * inv_scale},
      {row[2] * inv_scale, row[3] * inv_scale}});
    const auto & armor_key_points = armors_key_points.back();
    float min_x = armor_key_points[0].x;
    float max_x = armor_key_points[0].x;
    float min_y = armor_key_points[0].y;
    float max_y = armor_key_points[0].y;

    for (int i = 1; i < 4; ++i) {
      if (armor_key_points[i].x < min_x) min_x = armor_key_points[i].x;
      if (armor_key_points[i].x > max_x) max_x = armor_key_points[i].x;
      if (armor_key_points[i].y < min_y) min_y = armor_key_points[i].y;
      if (armor_key_points[i].y > max_y) max_y = armor_key_points[i].y;
    }

    cv::Rect rect(min_x, min_y, max_x - min_x, max_y - min_y);

    color_ids.emplace_back(_color_id);
    num_ids.emplace_back(_class_id);
    boxes.emplace_back(rect);
    confidences.emplace_back(score);
  }

  profiler_.mark(DetectStage::decode);
  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);
  profiler_.mark(DetectStage::nms);
  profiler_.candidates(output.rows, static_cast<int>(boxes.size()), static_cast<int>(indices.size()));

  std::list<Armor> armors;
  for (const auto & i : indices) {
    if (use_roi_) {
      armors.emplace_back(
        color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i], offset_);
    } else {
      armors.emplace_back(color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i]);
    }
  }

  tmp_img_ = bgr_img;
  profiler_.mark(DetectStage::construct);
  for (auto it = armors.begin(); it != armors.end();) {
    if (!check_name(*it)) {
      it = armors.erase(it);
      profiler_.mark(DetectStage::filter);
      continue;
    }

    if (!check_type(*it)) {
      it = armors.erase(it);
      profiler_.mark(DetectStage::filter);
      continue;
    }
    profiler_.mark(DetectStage::filter);
    // 使用传统方法二次矫正角点
    if (use_traditional_) {
      detector_.detect(*it, bgr_img);
      profiler_.mark(DetectStage::refine);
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

bool YOLOV5::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于神经网络的迭代
  // if (name_ok && !confidence_ok) save(armor);

  return name_ok && confidence_ok;
}

bool YOLOV5::check_type(const Armor & armor) const
{
  auto name_ok = (armor.type == ArmorType::small)
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
                      armor.name != ArmorName::outpost);

  // 保存异常的图案，用于神经网络的迭代
  // if (!name_ok) save(armor);

  return name_ok;
}

cv::Point2f YOLOV5::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

void YOLOV5::draw_detections(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const
{
  auto detection = img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});
  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {} {} {}", armor.confidence, COLORS[armor.color], ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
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

void YOLOV5::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  auto img_path = fmt::format("{}/{}_{}.jpg", save_path_, ARMOR_NAMES.at(armor.name), file_name);
  cv::imwrite(img_path, tmp_img_);
}

double YOLOV5::sigmoid(double x)
{
  if (x > 0)
    return 1.0 / (1.0 + exp(-x));
  else
    return exp(x) / (1.0 + exp(x));
}

std::list<Armor> YOLOV5::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return parse(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim
