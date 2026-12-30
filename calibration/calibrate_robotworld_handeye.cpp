#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <sstream>
#include <stdexcept>
#include <string_view>

#include "calibration/chessboard.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{no-display     | false                    | 批量处理，不显示图片或等待按键 }"
  "{summary-json   |                          | JSON 标定结果输出文件路径 }"
  "{@input-folder  | assets/img_with_q        | 输入文件夹路径   }";

namespace
{
// 在 OpenCV 解析位置参数前取出 --summary-json 及其路径。
bool parse_summary_path(int & argc, char * argv[], std::filesystem::path & path)
{
  constexpr std::string_view prefix = "--summary-json=";
  int kept = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    std::string_view value;
    if (arg == "--summary-json") {
      if (++i == argc || argv[i][0] == '-') {
        fmt::print(stderr, "--summary-json requires a file path\n");
        return false;
      }
      value = argv[i];
    } else if (arg.substr(0, prefix.size()) == prefix) {
      value = arg.substr(prefix.size());
    } else {
      argv[kept++] = argv[i];
      continue;
    }

    path = value;
    if (value.find_first_not_of(" \t\r\n\v\f") == std::string_view::npos ||
        !path.has_filename() || path.filename() == "." || path.filename() == "..") {
      fmt::print(stderr, "--summary-json requires a non-blank file path\n");
      return false;
    }
    std::error_code ec;
    if (std::filesystem::is_directory(path, ec)) {
      fmt::print(stderr, "--summary-json path is a directory: {}\n", path.string());
      return false;
    }
    if (ec && ec != std::errc::no_such_file_or_directory) {
      fmt::print(stderr, "Invalid --summary-json path '{}': {}\n", path.string(), ec.message());
      return false;
    }
  }
  argc = kept;
  argv[argc] = nullptr;
  return true;
}

void write_json_string(std::ostream & out, const std::string & value)
{
  constexpr char hex[] = "0123456789abcdef";
  out << '"';
  for (char ch : value) {
    const auto byte = static_cast<unsigned char>(ch);
    if (byte < 0x20) {
      out << "\\u00" << hex[byte >> 4] << hex[byte & 15];
    } else {
      if (ch == '"' || ch == '\\') out << '\\';
      out << ch;
    }
  }
  out << '"';
}

void write_summary(
  const std::filesystem::path & path, const std::string & input_folder, std::size_t used_pairs,
  const std::vector<double> & R_gimbal2imubody_data, const cv::Mat & R_camera2gimbal,
  const cv::Mat & t_camera2gimbal, const cv::Mat & R_board2world, const cv::Mat & t_board2world)
{
  std::ostringstream json;
  json.imbue(std::locale::classic());
  json << std::setprecision(std::numeric_limits<double>::max_digits10);
  json << "{\n  \"input_folder\": ";
  write_json_string(json, input_folder);
  json << ",\n  \"used_pairs\": " << used_pairs;

  // 与 YAML 保持一致，按行展开矩阵，平移量单位为米。
  const auto write_array = [&](const char * name, const cv::Mat & data) {
    json << ",\n  \"" << name << "\": [";
    const auto first = data.begin<double>();
    const auto last = data.end<double>();
    for (auto it = first; it != last; ++it) {
      if (!std::isfinite(*it)) throw std::runtime_error(std::string("non-finite value in ") + name);
      if (it != first) json << ", ";
      json << *it;
    }
    json << ']';
  };
  write_array("R_gimbal2imubody", cv::Mat(R_gimbal2imubody_data));
  write_array("R_camera2gimbal", R_camera2gimbal);
  write_array("t_camera2gimbal", t_camera2gimbal);
  write_array("R_board2world", R_board2world);
  write_array("t_board2world", t_board2world);
  json << "\n}\n";

  if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
  std::ofstream file;
  file.exceptions(std::ios::failbit | std::ios::badbit);
  file.open(path, std::ios::binary);
  file << json.str();
  file.close();
}
}  // namespace

std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers_3d;

  for (int i = 0; i < pattern_size.height; i++) {
    for (int j = 0; j < pattern_size.width; j++) {
      float x = 0;
      float y = (-j + 0.5 * pattern_size.width) * center_distance;
      float z = (-i + 0.5 * pattern_size.height) * center_distance;
      centers_3d.push_back({x, y, z});
    }
  }

  return centers_3d;
}

Eigen::Quaterniond read_q(const std::string & q_path)
{
  std::ifstream q_file(q_path);
  double w, x, y, z;
  if (!(q_file >> w >> x >> y >> z))
    throw std::runtime_error("无法读取配套四元数：" + q_path);
  return {w, x, y, z};
}

void load(
  const std::string & input_folder, const std::string & config_path,
  std::vector<double> & R_gimbal2imubody_data, std::vector<cv::Mat> & R_world2gimbal_list,
  std::vector<cv::Mat> & t_world2gimbal_list, std::vector<cv::Mat> & rvecs,
  std::vector<cv::Mat> & tvecs, bool display)
{
  // 读取yaml参数
  auto yaml = YAML::LoadFile(config_path);
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();

  cv::Size pattern_size(pattern_cols, pattern_rows);
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody(R_gimbal2imubody_data.data());
  cv::Matx33d camera_matrix(camera_matrix_data.data());
  cv::Mat distort_coeffs(distort_coeffs_data);

  for (int i = 1; true; i++) {
    // 读取图片和对应四元数
    auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    auto q_path = fmt::format("{}/{}.txt", input_folder, i);
    auto img = cv::imread(img_path);
    if (img.empty()) break;
    Eigen::Quaterniond q = read_q(q_path);

    // 计算云台的欧拉角
    Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
    Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;

    // 识别标定板
    std::vector<cv::Point2f> centers_2d;
    auto success = calibration::find_chessboard_corners(img, pattern_size, centers_2d);

    if (display) {
      const Eigen::Vector3d ypr = tools::eulers(R_gimbal2world, 2, 1, 0) * 57.3;
      auto drawing = img.clone();
      tools::draw_text(drawing, fmt::format("yaw   {:.2f}", ypr[0]), {40, 40}, {0, 0, 255});
      tools::draw_text(drawing, fmt::format("pitch {:.2f}", ypr[1]), {40, 80}, {0, 0, 255});
      tools::draw_text(drawing, fmt::format("roll  {:.2f}", ypr[2]), {40, 120}, {0, 0, 255});
      cv::drawChessboardCorners(drawing, pattern_size, centers_2d, success);
      cv::resize(drawing, drawing, {}, 0.5, 0.5);
      cv::imshow("Press any to continue", drawing);
      cv::waitKey(0);
    }

    // 输出识别结果
    fmt::print("[{}] {}\n", success ? "success" : "failure", img_path);
    std::fflush(stdout);
    if (!success) continue;

    // 计算所需的数据
    Eigen::Matrix3d R_world2gimbal = R_gimbal2world.transpose();
    cv::Mat t_world2gimbal = (cv::Mat_<double>(3, 1) << 0, 0, 0);
    cv::Mat R_world2gimbal_cv;
    cv::eigen2cv(R_world2gimbal, R_world2gimbal_cv);
    cv::Mat rvec, tvec;
    auto centers_3d_ = centers_3d(pattern_size, center_distance_mm);
    cv::solvePnP(
      centers_3d_, centers_2d, camera_matrix, distort_coeffs, rvec, tvec, false, cv::SOLVEPNP_IPPE);

    // 记录所需的数据
    R_world2gimbal_list.emplace_back(R_world2gimbal_cv);
    t_world2gimbal_list.emplace_back(t_world2gimbal);
    rvecs.emplace_back(rvec);
    tvecs.emplace_back(tvec);
  }
  fmt::print("已加载 {} 组实拍图片与姿态，开始 robot-world 手眼求解\n", rvecs.size());
  std::fflush(stdout);
}

void print_yaml(
  const std::vector<double> & R_gimbal2imubody_data, const cv::Mat & R_camera2gimbal,
  const cv::Mat & t_camera2gimbal, const Eigen::Vector3d & camera_ypr, double distance,
  const Eigen::Vector3d & board_ypr)
{
  YAML::Emitter result;
  std::vector<double> R_camera2gimbal_data(
    R_camera2gimbal.begin<double>(), R_camera2gimbal.end<double>());
  std::vector<double> t_camera2gimbal_data(
    t_camera2gimbal.begin<double>(), t_camera2gimbal.end<double>());

  result << YAML::BeginMap;
  result << YAML::Key << "R_gimbal2imubody";
  result << YAML::Value << YAML::Flow << R_gimbal2imubody_data;
  result << YAML::Newline;
  result << YAML::Newline;
  result << YAML::Comment(fmt::format(
    "相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", camera_ypr[0], camera_ypr[1],
    camera_ypr[2]));
  result << YAML::Newline;
  result << YAML::Comment(fmt::format("标定板到世界坐标系原点的水平距离: {:.2f} m", distance));
  result << YAML::Newline;
  result << YAML::Comment(fmt::format(
    "标定板同竖直摆放时的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", board_ypr[0], board_ypr[1],
    board_ypr[2]));
  result << YAML::Key << "R_camera2gimbal";
  result << YAML::Value << YAML::Flow << R_camera2gimbal_data;
  result << YAML::Key << "t_camera2gimbal";
  result << YAML::Value << YAML::Flow << t_camera2gimbal_data;
  result << YAML::Newline;
  result << YAML::EndMap;

  fmt::print("\n{}\n", result.c_str());
}

int main(int argc, char * argv[])
{
  // 读取命令行参数
  std::filesystem::path summary_path;
  if (!parse_summary_path(argc, argv, summary_path)) return 1;
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_folder = cli.get<std::string>(0);
  auto config_path = cli.get<std::string>("config-path");
  const bool display = !cli.get<bool>("no-display");

  // 从输入文件夹中加载标定所需的数据
  std::vector<double> R_gimbal2imubody_data;
  std::vector<cv::Mat> R_world2gimbal_list, t_world2gimbal_list;
  std::vector<cv::Mat> rvecs, tvecs;
  load(
    input_folder, config_path, R_gimbal2imubody_data, R_world2gimbal_list, t_world2gimbal_list,
    rvecs, tvecs, display);

  // 手眼标定
  cv::Mat R_gimbal2camera, t_gimbal2camera;
  cv::Mat R_world2board, t_world2board;
  cv::calibrateRobotWorldHandEye(
    rvecs, tvecs, R_world2gimbal_list, t_world2gimbal_list, R_world2board, t_world2board,
    R_gimbal2camera, t_gimbal2camera);
  t_gimbal2camera /= 1e3;  // mm to m
  t_world2board /= 1e3;    // mm to m

  // 计算所需的数据
  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::Mat R_board2world, t_board2world;
  cv::transpose(R_gimbal2camera, R_camera2gimbal);
  cv::transpose(R_world2board, R_board2world);
  t_camera2gimbal = -R_camera2gimbal * t_gimbal2camera;
  t_board2world = -R_board2world * t_world2board;

  // 计算相机同理想情况的偏角
  Eigen::Matrix3d R_camera2gimbal_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eigen;
  Eigen::Vector3d camera_ypr = tools::eulers(R_camera2ideal, 1, 0, 2) * 57.3;  // degree

  // 计算标定板到世界坐标系原点的水平距离
  auto x = t_board2world.at<double>(0);
  auto y = t_board2world.at<double>(1);
  auto distance = std::sqrt(x * x + y * y);

  // 计算标定板同竖直摆放时的偏角
  Eigen::Matrix3d R_board2world_eigen;
  cv::cv2eigen(R_board2world, R_board2world_eigen);
  Eigen::Vector3d board_ypr = tools::eulers(R_board2world_eigen, 2, 1, 0) * 57.3;  // degree

  // 输出yaml
  print_yaml(
    R_gimbal2imubody_data, R_camera2gimbal, t_camera2gimbal, camera_ypr, distance, board_ypr);

  if (!summary_path.empty()) {
    try {
      write_summary(
        summary_path, input_folder, rvecs.size(), R_gimbal2imubody_data, R_camera2gimbal,
        t_camera2gimbal, R_board2world, t_board2world);
    } catch (const std::exception & e) {
      fmt::print(stderr, "Failed to write --summary-json '{}': {}\n", summary_path.string(), e.what());
      return 1;
    }
  }
}
