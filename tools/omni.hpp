#ifndef TOOLS__OMNI_HPP
#define TOOLS__OMNI_HPP

#include <nlohmann/json.hpp>
#include <omniscope/marker.hpp>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace tools
{
namespace omni
{
bool init(const std::string & config_path, const std::string & default_sender);
void shutdown();
bool enabled();

void plot(const nlohmann::json & data);
void image(const cv::Mat & image, const std::string & stream);
void log(const std::string & level, const std::string & message);
void marker(const ::omniscope::Marker & marker);
void markers(const std::vector<::omniscope::Marker> & markers);
void tf(const ::omniscope::TransformStamped & transform);
}  // namespace omni
}  // namespace tools

#endif  // TOOLS__OMNI_HPP
