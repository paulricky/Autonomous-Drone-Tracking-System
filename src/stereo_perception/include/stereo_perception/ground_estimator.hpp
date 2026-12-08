#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <string>

namespace robotics::perception {
struct GroundEstimate {
  bool valid{};
  cv::Vec3d normal{0, 0, 1};
  double distance{}, variance{}, inlier_fraction{};
  std::size_t samples{};
  std::string detail{"ground unavailable: insufficient stereo support"};
};
// Fixed sample/iteration bounds; no map or visual-localization validity required.
// up is gravity-opposed in body coordinates. A nominal up is diagnostic only.
class GroundEstimator {
 public:
  GroundEstimate estimate(const cv::Mat& depth, const cv::Mat& projection,
                          const cv::Matx44d& body_from_camera, cv::Vec3d up, double focal_baseline,
                          double timing_uncertainty);

 private:
  std::array<cv::Vec3d, 4800> points_{};
  std::array<double, 4800> depths_{};
};
}  // namespace robotics::perception
