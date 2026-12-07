#include "robotics_core/trajectory_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robotics::control {
TrajectoryTracker::TrajectoryTracker(TrackerConfig config) : config_(config) {
  for (double value :
       {config_.kp, config_.kd, config_.max_acceleration, config_.max_error, config_.state_timeout})
    if (!std::isfinite(value))
      throw std::invalid_argument("nonfinite tracker configuration");
  if (config_.kp < 0 || config_.kd < 0 || config_.max_acceleration <= 0 || config_.max_error <= 0 ||
      config_.state_timeout <= 0 || !std::isfinite(config_.ki) || config_.ki < 0 ||
      !std::isfinite(config_.integral_limit) || config_.integral_limit < 0 ||
      (config_.ki > 0 && config_.integral_limit <= 0))
    throw std::invalid_argument("invalid tracker configuration");
}
std::optional<Command> TrajectoryTracker::update(double now, const Reference& ref,
                                                 const State& state) {
  failure_reason_.clear();
  if (!state.valid || !std::isfinite(now) || now - state.stamp > config_.state_timeout ||
      now < state.stamp) {
    failure_reason_ = "invalid or stale localization";
    reset();
    return std::nullopt;
  }
  Command out;
  double squared_error = 0.0;
  Vector3 candidate = integral_, error_vector{};
  const double dt =
      last_update_ >= 0 && now > last_update_ && now - last_update_ <= config_.state_timeout
          ? now - last_update_
          : 0;
  last_update_ = now;
  for (std::size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(state.position[i]) || !std::isfinite(state.velocity[i]) ||
        !std::isfinite(ref.position[i]) || !std::isfinite(ref.velocity[i]) ||
        !std::isfinite(ref.acceleration[i]) || !std::isfinite(ref.stamp)) {
      failure_reason_ = "non-finite state or reference";
      return std::nullopt;
    }
    const double error = ref.position[i] - state.position[i];
    error_vector[i] = error;
    candidate[i] =
        std::clamp(integral_[i] + error * dt, -config_.integral_limit, config_.integral_limit);
    squared_error += error * error;
    out.acceleration[i] = ref.acceleration[i] + config_.kp * error +
                          config_.kd * (ref.velocity[i] - state.velocity[i]) +
                          config_.ki * candidate[i];
  }
  out.tracking_error = std::sqrt(squared_error);
  if (out.tracking_error > config_.max_error) {
    failure_reason_ = "excessive tracking error";
    return std::nullopt;
  }
  double norm2 = 0.0;
  for (const auto value : out.acceleration)
    norm2 += value * value;
  const double norm = std::sqrt(norm2);
  double drives_saturation = 0;
  for (std::size_t i = 0; i < 3; ++i)
    drives_saturation += error_vector[i] * out.acceleration[i];
  if (norm <= config_.max_acceleration || drives_saturation <= 0)
    integral_ = candidate;
  if (norm > config_.max_acceleration) {
    out.saturated = true;
    for (auto& value : out.acceleration)
      value *= config_.max_acceleration / norm;
  }
  return out;
}
}  // namespace robotics::control
