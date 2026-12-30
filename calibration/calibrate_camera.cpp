#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "calibration/chessboard.hpp"

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明 }"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{@input-folder  | assets/img_with_q        | 输入图片目录 }"
  "{display        | false                    | 逐张显示角点并等待按键，默认批处理 }"
  "{output o       |                          | 标定结果 YAML 输出路径 }"
  "{summary-json   |                          | 标定摘要 JSON 输出路径 }";

namespace fs = std::filesystem;

// OpenCV treats a bare option as a boolean. Join separate path arguments before parsing.
std::vector<std::string> normalize_args(int argc, char * argv[])
{
  std::vector<std::string> args{argv[0]};
  bool has_summary = false;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    const auto sep = arg.find('=');
    const auto key = arg.substr(0, sep);
    const bool summary = key == "--summary-json" || key == "-summary-json";
    if (summary || key == "--output" || key == "-output" || key == "-o" || key == "--o" ||
        key == "--config-path" || key == "-config-path" || key == "-c" || key == "--c") {
      if (summary && has_summary)
        throw std::runtime_error("--summary-json 只能指定一次");
      if (summary) has_summary = true;
      if (sep == std::string::npos) {
        if (i + 1 >= argc || argv[i + 1][0] == '-')
          throw std::runtime_error(fmt::format("{} 缺少路径参数", key));
        arg += '=';
        arg += argv[++i];
      }
      if (arg.find_first_not_of(" \t\r\n\f\v", key.size() + 1) == std::string::npos)
        throw std::runtime_error(fmt::format("{} 的路径不能为空", key));
    }
    args.push_back(std::move(arg));
  }
  return args;
}

std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, float distance)
{
  std::vector<cv::Point3f> points;
  for (int row = 0; row < pattern_size.height; ++row)
    for (int col = 0; col < pattern_size.width; ++col)
      points.emplace_back(col * distance, row * distance, 0);
  return points;
}

size_t load(
  const std::string & input_folder, const std::string & config_path, cv::Size & img_size,
  std::vector<std::vector<cv::Point3f>> & obj_points,
  std::vector<std::vector<cv::Point2f>> & img_points, bool display)
{
  const auto folder = fs::absolute(input_folder).lexically_normal();
  if (!fs::is_directory(folder))
    throw std::runtime_error(fmt::format("输入图片目录不存在：{}", folder.string()));

  const auto yaml = YAML::LoadFile(config_path);
  const cv::Size pattern_size(yaml["pattern_cols"].as<int>(), yaml["pattern_rows"].as<int>());
  const auto distance = yaml["center_distance_mm"].as<double>();
  if (pattern_size.width < 2 || pattern_size.height < 2 || !std::isfinite(distance) || distance <= 0)
    throw std::runtime_error("标定板内角点数量或间距无效");

  std::vector<fs::path> images;
  for (const auto & entry : fs::directory_iterator(folder)) {
    if (!entry.is_regular_file()) continue;
    auto extension = entry.path().extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (extension == ".jpg" || extension == ".jpeg" || extension == ".png" || extension == ".bmp")
      images.push_back(entry.path());
  }
  std::sort(images.begin(), images.end());
  if (images.empty())
    throw std::runtime_error(fmt::format("目录内没有 JPG/JPEG/PNG/BMP 图片：{}", folder.string()));

  const auto object_points = centers_3d(pattern_size, static_cast<float>(distance));
  fmt::print("图片目录：{}\n共 {} 张，棋盘格 {}×{} 内角点，间距 {} mm\n",
    folder.string(), images.size(), pattern_size.width, pattern_size.height, distance);
  std::fflush(stdout);

  for (size_t i = 0; i < images.size(); ++i) {
    const auto & path = images[i];
    fmt::print("[{}/{}] 正在读取和识别 {} ...\n", i + 1, images.size(), path.filename().string());
    std::fflush(stdout);
    auto image = cv::imread(path.string());
    if (image.empty()) {
      fmt::print("[跳过] 图片无法解码：{}\n", path.string());
      continue;
    }
    if (img_size.empty()) img_size = image.size();
    if (image.size() != img_size)
      throw std::runtime_error(fmt::format(
        "图片分辨率不一致：{} 是 {}×{}，前面图片是 {}×{}；请分目录标定",
        path.filename().string(), image.cols, image.rows, img_size.width, img_size.height));

    std::vector<cv::Point2f> corners;
    const bool detected = calibration::find_chessboard_corners(image, pattern_size, corners);
    fmt::print("[{}] {}\n", detected ? "success" : "failure", path.filename().string());
    std::fflush(stdout);
    if (display) {
      cv::drawChessboardCorners(image, pattern_size, corners, detected);
      cv::resize(image, image, {}, 0.5, 0.5);
      cv::imshow("Any key: next; q/Esc: cancel", image);
      const int key = cv::waitKey(0);
      if (key == 'q' || key == 'Q' || key == 27)
        throw std::runtime_error("用户取消标定");
    }
    if (!detected) continue;
    img_points.push_back(std::move(corners));
    obj_points.push_back(object_points);
  }
  if (display) cv::destroyAllWindows();
  fmt::print("读图结束：{} / {} 张有效，分辨率 {}×{}\n",
    img_points.size(), images.size(), img_size.width, img_size.height);
  std::fflush(stdout);
  if (img_points.size() < 3)
    throw std::runtime_error("有效棋盘格照片不足 3 张，无法求解内参；请补拍完整棋盘格的不同倾斜姿态");
  return images.size();
}

void print_yaml(
  const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs, const cv::Size & image_size,
  size_t views, double rms, double mean_error, const std::string & output_path)
{
  YAML::Emitter result;
  result.SetDoublePrecision(17);
  const std::vector<double> camera_matrix_data(camera_matrix.begin<double>(), camera_matrix.end<double>());
  const std::vector<double> distort_coeffs_data(distort_coeffs.begin<double>(), distort_coeffs.end<double>());
  result << YAML::BeginMap;
  result << YAML::Comment(fmt::format("平均重投影误差: {:.6f}px; RMS: {:.6f}px", mean_error, rms));
  result << YAML::Key << "image_width" << YAML::Value << image_size.width;
  result << YAML::Key << "image_height" << YAML::Value << image_size.height;
  result << YAML::Key << "calibration_images" << YAML::Value << views;
  result << YAML::Key << "rms_reprojection_error" << YAML::Value << rms;
  result << YAML::Key << "mean_reprojection_error" << YAML::Value << mean_error;
  result << YAML::Key << "camera_matrix" << YAML::Value << YAML::Flow << camera_matrix_data;
  result << YAML::Key << "distort_coeffs" << YAML::Value << YAML::Flow << distort_coeffs_data;
  result << YAML::EndMap;
  fmt::print("\n{}\n", result.c_str());
  if (!output_path.empty()) {
    const fs::path path(output_path);
    if (!path.parent_path().empty()) fs::create_directories(path.parent_path());
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(path);
    file << result.c_str() << '\n';
    file.close();
    fmt::print("标定结果已写入：{}\n", fs::absolute(path).string());
  }
}

std::string escape_json(const std::string & value)
{
  std::string escaped;
  for (char ch : value) {
    const auto byte = static_cast<unsigned char>(ch);
    if (byte < 0x20) {
      escaped += fmt::format("\\u{:04x}", byte);
    } else {
      if (ch == '"' || ch == '\\') escaped += '\\';
      escaped += ch;
    }
  }
  return escaped;
}

void write_summary(
  const fs::path & path, const std::string & input_folder, size_t total_images, size_t valid_images,
  const cv::Size & image_size, double mean_error, const cv::Mat & camera_matrix,
  const cv::Mat & distort_coeffs)
{
  try {
    if (!std::isfinite(mean_error))
      throw std::runtime_error("平均重投影误差不是有限值");
    if (!path.parent_path().empty()) fs::create_directories(path.parent_path());
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(path);
    file.imbue(std::locale::classic());
    file << std::setprecision(std::numeric_limits<double>::max_digits10);
    const auto write_array = [&file](const cv::Mat & values) {
      file << '[';
      const auto begin = values.begin<double>();
      const auto end = values.end<double>();
      for (auto it = begin; it != end; ++it) {
        if (it != begin) file << ", ";
        file << *it;
      }
      file << ']';
    };
    file << "{\n  \"input_folder\": \"" << escape_json(input_folder) << "\",\n"
         << "  \"total_images\": " << total_images << ",\n"
         << "  \"valid_images\": " << valid_images << ",\n"
         << "  \"image_width\": " << image_size.width << ",\n"
         << "  \"image_height\": " << image_size.height << ",\n"
         << "  \"reprojection_error_px\": " << mean_error << ",\n"
         << "  \"camera_matrix\": ";
    write_array(camera_matrix);
    file << ",\n  \"distort_coeffs\": ";
    write_array(distort_coeffs);
    file << "\n}\n";
    file.close();
  } catch (const std::exception & e) {
    throw std::runtime_error(fmt::format("--summary-json 写入失败（{}）：{}", path.string(), e.what()));
  }
}

int main(int argc, char * argv[])
{
  try {
    const auto args = normalize_args(argc, argv);
    std::vector<const char *> parsed_args;
    for (const auto & arg : args) parsed_args.push_back(arg.c_str());
    cv::CommandLineParser cli(static_cast<int>(parsed_args.size()), parsed_args.data(), keys);
    if (cli.has("help")) {
      cli.printMessage();
      return 0;
    }
    const auto input_folder = cli.get<std::string>(0);
    const auto config_path = cli.get<std::string>("config-path");
    const auto display = cli.get<bool>("display");
    const auto output_path = cli.get<std::string>("output");
    const auto summary_path = cli.get<std::string>("summary-json");
    if (!cli.check()) {
      cli.printErrors();
      return 1;
    }
    if (!summary_path.empty()) {
      if (fs::is_directory(summary_path))
        throw std::runtime_error(fmt::format("--summary-json 需要文件路径，不能使用目录：{}", summary_path));
      if (!output_path.empty() &&
          (fs::weakly_canonical(fs::absolute(summary_path)) == fs::weakly_canonical(fs::absolute(output_path)) ||
           (fs::exists(summary_path) && fs::exists(output_path) && fs::equivalent(summary_path, output_path))))
        throw std::runtime_error("--summary-json 和 --output 不能指向同一文件");
    }

    cv::Size image_size;
    std::vector<std::vector<cv::Point3f>> object_points;
    std::vector<std::vector<cv::Point2f>> image_points;
    const auto total_images =
      load(input_folder, config_path, image_size, object_points, image_points, display);

    fmt::print("开始内参求解（{} 张实拍照片，QR 分解，固定 k3）...\n", image_points.size());
    std::fflush(stdout);
    const auto start = std::chrono::steady_clock::now();
    cv::Mat camera_matrix, distort_coeffs;
    std::vector<cv::Mat> rvecs, tvecs;
    const double rms = cv::calibrateCamera(
      object_points, image_points, image_size, camera_matrix, distort_coeffs, rvecs, tvecs,
      cv::CALIB_FIX_K3 | cv::CALIB_USE_QR,
      {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-10});
    if (!std::isfinite(rms) || !cv::checkRange(camera_matrix) || !cv::checkRange(distort_coeffs))
      throw std::runtime_error("标定求解没有得到有限参数，请补拍更清晰且倾斜角度不同的棋盘格照片");

    double error_sum = 0;
    size_t total_points = 0;
    for (size_t i = 0; i < object_points.size(); ++i) {
      std::vector<cv::Point2f> reprojected;
      cv::projectPoints(object_points[i], rvecs[i], tvecs[i], camera_matrix, distort_coeffs, reprojected);
      for (size_t j = 0; j < reprojected.size(); ++j)
        error_sum += cv::norm(image_points[i][j] - reprojected[j]);
      total_points += reprojected.size();
    }
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const double mean_error = error_sum / total_points;
    fmt::print("求解完成，用时 {:.1f}s；RMS {:.6f}px，平均重投影误差 {:.6f}px\n",
      elapsed, rms, mean_error);
    print_yaml(camera_matrix, distort_coeffs, image_size, image_points.size(), rms, mean_error, output_path);
    if (!summary_path.empty())
      write_summary(summary_path, input_folder, total_images, image_points.size(), image_size,
        mean_error, camera_matrix, distort_coeffs);
  } catch (const std::exception & e) {
    fmt::print(stderr, "标定失败：{}\n", e.what());
    return 1;
  }
  return 0;
}
