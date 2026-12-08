#pragma once
#include <array>

#include "stereo_perception/stereo_pipeline.hpp"

namespace robotics::perception {
enum class LocalizationQuality { initializing, tracking, lost };
struct EstimatedState {
  cv::Matx44d world_from_camera{cv::Matx44d::eye()};
  cv::Vec3d velocity{};
  double timestamp{};
  LocalizationQuality quality{LocalizationQuality::initializing};
  bool usable(double now, double max_age = .5) const;
};
struct FusionConfig {
  cv::Matx44d body_from_camera{cv::Matx44d::eye()};
  double visual_position_variance{}, visual_attitude_variance{}, bias_walk_variance{},
      gyro_bias_walk_variance{};
  double max_position_variance{}, max_visual_age{}, max_imu_gap{}, stationary_acceleration_error{};
  double stationary_rate{}, timestamp_uncertainty{}, range_variance{}, range_ground_distance{};
  std::size_t stationary_samples{50};
};
struct InertialSample {
  double stamp{};
  cv::Vec3d specific_force{}, angular_velocity{};
  cv::Matx33d relative_world_from_body{cv::Matx33d::eye()};
  double acceleration_variance{}, attitude_variance{}, angular_variance{};
};
struct FusedState {
  cv::Matx44d world_from_body{cv::Matx44d::eye()};
  cv::Vec3d velocity{}, bias{}, angular_velocity{};
  cv::Matx<double, 9, 9> covariance{cv::Matx<double, 9, 9>::eye()};
  double stamp{}, last_visual{}, attitude_variance{}, angular_variance{};
  bool initialized{}, healthy{};
};
// Relative stereo odometry with optional measured IMU/range fusion in a bounded
// delayed-state history. No simulator truth enters estimation.
class StateEstimator {
 public:
  explicit StateEstimator(cv::Matx44d initial_pose = camera_pose({0, 0, 1}));
  EstimatedState update(const OdometryResult&, double timestamp);
  void reset(cv::Matx44d initial_pose);
  const EstimatedState& state() const {
    return state_;
  }
  void configure_fusion(const FusionConfig&);
  bool inertial(const InertialSample&);
  bool range(double distance_m, double stamp, double variance);
  FusedState fused(double now) const;
  bool fusion_enabled() const {
    return fusion_enabled_;
  }
  const char* fusion_status() const {
    return fusion_lost_    ? fusion_failure_
           : history_size_ ? "initialized; freshness/covariance gates active"
                           : "awaiting stationary visual/IMU initialization";
  }

 private:
  EstimatedState state_;
  bool initialized_{};
  bool lost_{};
  struct FusionFrame {
    FusedState state;
    InertialSample input;
    double range_distance{-1}, range_variance{};
  };
  FusedState propagate(const FusedState&, const InertialSample&) const;
  void correct_visual(const EstimatedState&);
  bool correct_range(FusedState&, double distance, double variance);
  FusionConfig fusion_config_;
  bool fusion_enabled_{}, fusion_lost_{};
  const char* fusion_failure_{"none"};
  std::array<FusionFrame, 64> history_{};
  std::size_t history_head_{}, history_size_{}, stationary_count_{};
  cv::Vec3d stationary_bias_sum_{};
  double yaw_alignment_{}, last_inertial_stamp_{};
  double last_range_stamp_{};
  FusionFrame& frame(std::size_t i) {
    return history_[(history_head_ + i) % history_.size()];
  }
  const FusionFrame& frame(std::size_t i) const {
    return history_[(history_head_ + i) % history_.size()];
  }
};
}  // namespace robotics::perception
