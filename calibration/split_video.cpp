#include <fmt/format.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace fs = std::filesystem;

// 定义命令行参数
const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明 }"
  "{start-index s  |                        | 视频起始帧下标    }"
  "{end-index e    |                        | 视频结束帧下标    }"
  "{summary-json   |                        | 可选的 JSON 摘要文件路径 }"
  "{output-path p  | records/Big/2024-05-14_11-6-26     | avi和txt文件的路径}"
  "{@input-path    |                        | avi和txt文件的路径}";

static std::string json_string(const std::string & value)
{
  std::ostringstream out;
  out << '"' << std::hex << std::setfill('0');
  for (unsigned char c : value) {
    if (c < 0x20) {
      out << "\\u" << std::setw(4) << static_cast<unsigned int>(c);
    } else {
      if (c == '"' || c == '\\') out << '\\';
      out << c;
    }
  }
  out << '"';
  return out.str();
}

int main(int argc, char * argv[])
{
  // 单独处理两种传参形式，避免 OpenCV 将摘要路径识别为视频路径。
  fs::path summary_path;
  const std::string option = "--summary-json";
  int cli_argc = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    std::string path;
    if (arg == option) {
      if (i + 1 < argc && argv[i + 1][0] != '-') path = argv[++i];
    } else if (arg.rfind(option + "=", 0) == 0) {
      path = arg.substr(option.size() + 1);
    } else {
      argv[cli_argc++] = argv[i];
      continue;
    }
    if (path.find_first_not_of(" \t\r\n\f\v") == std::string::npos) {
      std::cerr << "--summary-json requires a non-blank file path\n";
      return 1;
    }
    summary_path = path;
  }
  argv[cli_argc] = nullptr;
  cv::CommandLineParser cli(cli_argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_path = cli.get<std::string>(0);
  auto output_path = cli.get<std::string>("output-path");
  auto start_index = cli.get<int>("start-index");
  std::cout << start_index << std::endl;
  auto end_index = cli.get<int>("end-index");

  // 初始化绘图器和退出器
  tools::Exiter exiter;

  // 构造视频和文本文件路径
  auto video_path = fmt::format("{}.avi", input_path);
  auto text_path = fmt::format("{}.txt", input_path);
  auto outvideo_path = fmt::format("{}.avi", output_path);
  auto outtext_path = fmt::format("{}.txt", output_path);
  if (!summary_path.empty()) {
    try {
      if (!summary_path.has_filename() || fs::is_directory(summary_path)) {
        std::cerr << "--summary-json must name a file: " << summary_path << '\n';
        return 1;
      }
      if (summary_path.has_parent_path()) fs::create_directories(summary_path.parent_path());
      for (const auto & file : {video_path, text_path, outvideo_path, outtext_path}) {
        if (fs::weakly_canonical(summary_path) == fs::weakly_canonical(file) ||
            (fs::exists(summary_path) && fs::exists(file) && fs::equivalent(summary_path, file))) {
          std::cerr << "--summary-json conflicts with an input or output file: " << file << '\n';
          return 1;
        }
      }
    } catch (const fs::filesystem_error & e) {
      std::cerr << "Invalid --summary-json path " << summary_path << ": " << e.what() << '\n';
      return 1;
    }
  }
  cv::VideoCapture video(video_path);
  std::ifstream text(text_path);

  // 设置视频起始帧
  video.set(cv::CAP_PROP_POS_FRAMES, start_index);
  for (int i = 0; i < start_index; i++) {
    double t, w, x, y, z;
    text >> t >> w >> x >> y >> z;
  }
  // 获取原始视频的参数
  int frameWidth = video.get(cv::CAP_PROP_FRAME_WIDTH);
  int frameHeight = video.get(cv::CAP_PROP_FRAME_HEIGHT);
  double fps = video.get(cv::CAP_PROP_FPS);
  int fourcc = static_cast<int>(video.get(cv::CAP_PROP_FOURCC));

  // 创建输出文件
  cv::VideoWriter outvideo(outvideo_path, fourcc, fps, cv::Size(frameWidth, frameHeight));
  std::ofstream outtext(outtext_path);

  std::string line;
  cv::Mat img;
  int total_frames_read = 0;
  int saved_frames = 0;
  constexpr int frame_step = 1;

  // 循环处理视频帧
  for (int frame_count = start_index; !exiter.exit(); frame_count += frame_step) {
    if (end_index > 0 && frame_count > end_index) break;

    video.read(img);
    if (img.empty()) break;
    ++total_frames_read;

    outvideo.write(img);
    if (outvideo.isOpened()) ++saved_frames;

    getline(text, line);
    outtext << line << std::endl;

    cv::resize(img, img, cv::Size(img.size().width * 0.8, img.size().height * 0.8));
    cv::imshow("result", img);

    int key = cv::waitKey(1);
    if (key == 'q') break;
  }
  cv::destroyAllWindows();
  text.close();  // 关闭文件
  outtext.close();

  if (!summary_path.empty()) {
    const auto folder = fs::path(outvideo_path).parent_path();
    std::ofstream summary(summary_path);
    if (!summary) {
      std::cerr << "Cannot open --summary-json file: " << summary_path << '\n';
      return 1;
    }
    summary << "{\n"
            << "  \"input_video\": " << json_string(video_path) << ",\n"
            << "  \"output_folder\": " << json_string(folder.empty() ? "." : folder.string()) << ",\n"
            << "  \"total_frames_read\": " << total_frames_read << ",\n"
            << "  \"saved_frames\": " << saved_frames << ",\n"
            << "  \"frame_step\": " << frame_step << "\n}\n";
    summary.close();
    if (!summary) {
      std::cerr << "Failed to write --summary-json file: " << summary_path << '\n';
      return 1;
    }
  }

  return 0;
}
