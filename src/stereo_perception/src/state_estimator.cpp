#include "stereo_perception/state_estimator.hpp"

#include <cmath>
namespace robotics::perception {
bool EstimatedState::usable(double now, double age) const {
  return quality == LocalizationQuality::tracking && std::isfinite(now) && now >= timestamp &&
         now - timestamp <= age && cv::checkRange(cv::Mat(world_from_camera)) &&
         cv::checkRange(cv::Mat(velocity));
}
StateEstimator::StateEstimator(cv::Matx44d p) {
  reset(p);
}
void StateEstimator::reset(cv::Matx44d p) {
  if (!cv::checkRange(cv::Mat(p)))
    throw std::invalid_argument("non-finite initial pose");
  state_ = EstimatedState{};
  state_.world_from_camera = p;
  initialized_ = false;
  lost_ = false;
  fusion_lost_ = false;
  history_head_ = history_size_ = stationary_count_ = 0;
  stationary_bias_sum_ = {};
  last_inertial_stamp_ = 0;
  last_range_stamp_ = 0;
}
EstimatedState StateEstimator::update(const OdometryResult& o, double stamp) {
  if (!std::isfinite(stamp) || stamp <= 0 || (initialized_ && stamp <= state_.timestamp))
    throw std::invalid_argument("invalid estimator timestamp");
  if (!initialized_) {
    initialized_ = true;
    state_.timestamp = stamp;
    return state_;
  }
  const double dt = stamp - state_.timestamp;
  state_.timestamp = stamp;
  cv::Matx33d rotation;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      rotation(i, j) = o.previous_to_current(i, j);
  const bool geometry_valid = cv::checkRange(cv::Mat(o.previous_to_current)) &&
                              cv::norm(rotation * rotation.t() - cv::Matx33d::eye()) <= 1e-3 &&
                              std::abs(cv::determinant(rotation) - 1.) <= 1e-3 &&
                              std::abs(o.previous_to_current(3, 0)) <= 1e-9 &&
                              std::abs(o.previous_to_current(3, 1)) <= 1e-9 &&
                              std::abs(o.previous_to_current(3, 2)) <= 1e-9 &&
                              std::abs(o.previous_to_current(3, 3) - 1.) <= 1e-9;
  // Startup may include cold OpenCV initialization or insufficient texture.
  // No pose has been accepted yet, so keep initialization inhibited and use a
  // subsequent contiguous pair. Once tracking has begun, loss remains latched.
  if (!lost_ && state_.quality == LocalizationQuality::initializing && geometry_valid &&
      (!o.valid || dt > .5))
    return state_;
  if (lost_ || !o.valid || o.inliers < 20 || !std::isfinite(o.reprojection_error) ||
      o.reprojection_error < 0 || o.reprojection_error > 1.5 || dt > .5 || !geometry_valid) {
    lost_ = true;
    state_.quality = LocalizationQuality::lost;
    fusion_lost_ = true;
    fusion_failure_ = "visual localization lost";
    state_.velocity = {};
    return state_;
  }
  const cv::Matx44d pose = state_.world_from_camera * o.previous_to_current;
  cv::Vec3d v;
  for (int i = 0; i < 3; ++i)
    v[i] = (pose(i, 3) - state_.world_from_camera(i, 3)) / dt;
  cv::Vec3d r;
  cv::Rodrigues(rotation, r);
  if (cv::norm(v) > 3.0 || cv::norm(r) / dt > 3.0) {
    lost_ = true;
    state_.quality = LocalizationQuality::lost;
    fusion_lost_ = true;
    fusion_failure_ = "visual motion exceeds bounds";
    return state_;
  }
  const double alpha = dt / (.15 + dt);
  state_.velocity = (1 - alpha) * state_.velocity + alpha * v;
  state_.world_from_camera = pose;
  state_.quality = LocalizationQuality::tracking;
  if (fusion_enabled_) {
    correct_visual(state_);
    if (history_size_) {
      std::size_t index = 0;
      for (std::size_t i = 1; i < history_size_ && frame(i).state.stamp <= stamp; ++i)
        index = i;
      auto output = state_;
      const auto& fused_state = frame(index).state;
      output.world_from_camera = fused_state.world_from_body * fusion_config_.body_from_camera;
      output.velocity = fused_state.velocity;
      output.quality = fusion_lost_ ? LocalizationQuality::lost : LocalizationQuality::tracking;
      return output;
    }
  }
  return state_;
}

void StateEstimator::configure_fusion(const FusionConfig& c) {
  for (double v :
       {c.visual_position_variance, c.visual_attitude_variance, c.bias_walk_variance,
        c.gyro_bias_walk_variance, c.max_position_variance, c.max_visual_age, c.max_imu_gap,
        c.stationary_acceleration_error, c.stationary_rate, c.timestamp_uncertainty})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("measured fusion parameters required");
  // Legacy range corrections are optional. Stereo/IMU fusion has no IR prerequisite.
  if (!std::isfinite(c.range_variance) || !std::isfinite(c.range_ground_distance) ||
      c.range_variance < 0 || c.range_ground_distance < 0 ||
      ((c.range_variance > 0) != (c.range_ground_distance > 0)))
    throw std::invalid_argument(
        "optional range fusion requires both variance and ground reference");
  if (c.max_visual_age > .25 || c.max_imu_gap > .1 || c.stationary_samples < 20 ||
      c.stationary_samples > 1000 || !cv::checkRange(cv::Mat(c.body_from_camera)))
    throw std::invalid_argument("invalid fusion bounds or extrinsics");
  fusion_config_ = c;
  cv::Matx33d rotation;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      rotation(i, j) = c.body_from_camera(i, j);
  if (cv::norm(rotation * rotation.t() - cv::Matx33d::eye()) > 1e-6 ||
      std::abs(cv::determinant(rotation) - 1) > 1e-6 ||
      std::abs(c.body_from_camera(3, 0)) + std::abs(c.body_from_camera(3, 1)) +
              std::abs(c.body_from_camera(3, 2)) + std::abs(c.body_from_camera(3, 3) - 1) >
          1e-6)
    throw std::invalid_argument("fusion camera transform must be rigid and right handed");
  fusion_enabled_ = true;
  reset(state_.world_from_camera);
}
namespace {
cv::Matx33d rotation_of(const cv::Matx44d& pose) {
  cv::Matx33d r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      r(i, j) = pose(i, j);
  return r;
}
cv::Matx33d yaw_rotation(double yaw) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c, -s, 0, s, c, 0, 0, 0, 1};
}
double yaw_of(const cv::Matx33d& r) {
  return std::atan2(r(1, 0), r(0, 0));
}
bool valid_rotation(const cv::Matx33d& r) {
  return cv::checkRange(cv::Mat(r)) && cv::norm(r * r.t() - cv::Matx33d::eye()) < 1e-5 &&
         std::abs(cv::determinant(r) - 1) < 1e-5;
}
}  // namespace
FusedState StateEstimator::propagate(const FusedState& previous, const InertialSample& m) const {
  auto next = previous;
  const double dt = m.stamp - previous.stamp;
  const auto r = yaw_rotation(yaw_alignment_) * m.relative_world_from_body;
  const auto acceleration = r * (m.specific_force - previous.bias) - cv::Vec3d(0, 0, 9.80665);
  auto f = cv::Matx<double, 9, 9>::eye(), q = cv::Matx<double, 9, 9>::zeros();
  for (int i = 0; i < 3; ++i) {
    next.world_from_body(i, 3) += previous.velocity[i] * dt + .5 * acceleration[i] * dt * dt;
    next.velocity[i] += acceleration[i] * dt;
    f(i, i + 3) = dt;
    for (int j = 0; j < 3; ++j) {
      next.world_from_body(i, j) = r(i, j);
      f(i, j + 6) = -.5 * r(i, j) * dt * dt;
      f(i + 3, j + 6) = -r(i, j) * dt;
    }
    // Attitude uncertainty contributes g²*variance to acceleration uncertainty.
    const double av = m.acceleration_variance + 9.80665 * 9.80665 * m.attitude_variance;
    q(i, i) = av * std::pow(dt, 4) / 4;
    q(i + 3, i + 3) = av * dt * dt;
    q(i, i + 3) = q(i + 3, i) = av * dt * dt * dt / 2;
    q(i + 6, i + 6) = fusion_config_.bias_walk_variance * dt;
  }
  next.covariance = f * previous.covariance * f.t() + q;
  next.stamp = m.stamp;
  next.angular_velocity = m.angular_velocity;
  next.angular_variance = m.angular_variance;
  next.attitude_variance =
      std::max(m.attitude_variance, previous.attitude_variance + m.angular_variance * dt * dt +
                                        fusion_config_.gyro_bias_walk_variance * dt);
  return next;
}
bool StateEstimator::inertial(const InertialSample& m) {
  if (!fusion_enabled_ || fusion_lost_ || !std::isfinite(m.stamp) ||
      m.stamp <= last_inertial_stamp_ || !cv::checkRange(cv::Mat(m.specific_force)) ||
      !cv::checkRange(cv::Mat(m.angular_velocity)) || !valid_rotation(m.relative_world_from_body) ||
      !std::isfinite(m.acceleration_variance) || m.acceleration_variance <= 0 ||
      !std::isfinite(m.attitude_variance) || m.attitude_variance <= 0 ||
      !std::isfinite(m.angular_variance) || m.angular_variance <= 0)
    return false;
  if (last_inertial_stamp_ > 0 && m.stamp - last_inertial_stamp_ > fusion_config_.max_imu_gap &&
      history_size_) {
    fusion_lost_ = true;
    fusion_failure_ = "IMU timestamp gap exceeds bound";
    return false;
  }
  last_inertial_stamp_ = m.stamp;
  if (!history_size_) {
    if (state_.quality != LocalizationQuality::tracking || cv::norm(state_.velocity) > .05 ||
        cv::norm(m.angular_velocity) > fusion_config_.stationary_rate ||
        std::abs(cv::norm(m.specific_force) - 9.80665) >
            fusion_config_.stationary_acceleration_error) {
      stationary_count_ = 0;
      stationary_bias_sum_ = {};
      return false;
    }
    const auto body = state_.world_from_camera * fusion_config_.body_from_camera.inv();
    const auto raw = m.relative_world_from_body;
    yaw_alignment_ = yaw_of(rotation_of(body)) - yaw_of(raw);
    const auto aligned = yaw_rotation(yaw_alignment_) * raw;
    if (cv::norm(rotation_of(body) * cv::Vec3d(0, 0, 1) - aligned * cv::Vec3d(0, 0, 1)) > .1)
      return false;
    stationary_bias_sum_ += m.specific_force - aligned.t() * cv::Vec3d(0, 0, 9.80665);
    if (++stationary_count_ < fusion_config_.stationary_samples)
      return false;
    FusedState state;
    state.world_from_body = body;
    state.velocity = {};
    state.stamp = m.stamp;
    state.last_visual = state_.timestamp;
    state.initialized = true;
    state.healthy = true;
    state.bias = stationary_bias_sum_ / static_cast<double>(stationary_count_);
    state.covariance = cv::Matx<double, 9, 9>::eye() * fusion_config_.visual_position_variance;
    state.attitude_variance = m.attitude_variance;
    state.angular_variance = m.angular_variance;
    frame(0) = {state, m};
    history_size_ = 1;
    return true;
  }
  auto next = propagate(frame(history_size_ - 1).state, m);
  if (history_size_ == history_.size()) {
    history_head_ = (history_head_ + 1) % history_.size();
    --history_size_;
  }
  frame(history_size_++) = {next, m};
  return true;
}
void StateEstimator::correct_visual(const EstimatedState& visual) {
  if (!history_size_ || fusion_lost_)
    return;
  if (visual.timestamp < frame(0).state.stamp ||
      visual.timestamp > frame(history_size_ - 1).state.stamp + fusion_config_.max_imu_gap)
    return;
  std::size_t index = 0;
  for (std::size_t i = 1; i < history_size_ && frame(i).state.stamp <= visual.timestamp; ++i)
    index = i;
  auto& state = frame(index).state;
  const double offset = std::abs(visual.timestamp - state.stamp);
  if (offset > fusion_config_.max_imu_gap)
    return;
  const auto pose = visual.world_from_camera * fusion_config_.body_from_camera.inv();
  cv::Vec3d innovation;
  cv::Matx33d s =
      cv::Matx33d::eye() *
      (fusion_config_.visual_position_variance +
       std::pow((offset + fusion_config_.timestamp_uncertainty) * cv::norm(state.velocity), 2));
  for (int i = 0; i < 3; ++i) {
    innovation[i] = pose(i, 3) - state.world_from_body(i, 3);
    for (int j = 0; j < 3; ++j)
      s(i, j) += state.covariance(i, j);
  }
  bool invertible = false;
  const auto inverse = s.inv(cv::DECOMP_CHOLESKY, &invertible);
  // 99.9% chi-square gate for three measured position dimensions.
  if (!invertible || !cv::checkRange(cv::Mat(inverse)) ||
      innovation.dot(inverse * innovation) > 16.266) {
    fusion_lost_ = true;
    fusion_failure_ = "visual position innovation rejected";
    return;
  }
  cv::Matx<double, 9, 3> cross;
  for (int i = 0; i < 9; ++i)
    for (int j = 0; j < 3; ++j)
      cross(i, j) = state.covariance(i, j);
  const auto gain = cross * inverse;
  const auto correction = gain * innovation;
  for (int i = 0; i < 3; ++i) {
    state.world_from_body(i, 3) += correction(i);
    state.velocity[i] += correction(i + 3);
    state.bias[i] += correction(i + 6);
  }
  auto residual = cv::Matx<double, 9, 9>::eye();
  for (int i = 0; i < 9; ++i)
    for (int j = 0; j < 3; ++j)
      residual(i, j) -= gain(i, j);
  cv::Matx33d noise = s;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      noise(i, j) -= state.covariance(i, j);
  state.covariance = residual * state.covariance * residual.t() + gain * noise * gain.t();
  const double yaw_error = std::remainder(
      yaw_of(rotation_of(pose)) - yaw_of(rotation_of(state.world_from_body)), 2 * CV_PI);
  if (yaw_error * yaw_error >
      16.266 * (fusion_config_.visual_attitude_variance + state.attitude_variance)) {
    fusion_lost_ = true;
    fusion_failure_ = "visual yaw innovation rejected";
    return;
  }
  yaw_alignment_ += yaw_error * state.attitude_variance /
                    (state.attitude_variance + fusion_config_.visual_attitude_variance);
  state.attitude_variance *= fusion_config_.visual_attitude_variance /
                             (state.attitude_variance + fusion_config_.visual_attitude_variance);
  state.last_visual = visual.timestamp;
  for (std::size_t i = index + 1; i < history_size_; ++i) {
    frame(i).state = propagate(frame(i - 1).state, frame(i).input);
    if (frame(i).range_distance >= 0)
      correct_range(frame(i).state, frame(i).range_distance, frame(i).range_variance);
    frame(i).state.last_visual = visual.timestamp;
  }
}
bool StateEstimator::range(double distance, double stamp, double variance) {
  if (fusion_config_.range_variance <= 0 || !history_size_ || fusion_lost_ ||
      !std::isfinite(distance) || distance < .1 || distance > .8 || !std::isfinite(variance) ||
      variance < fusion_config_.range_variance || !std::isfinite(stamp) ||
      stamp <= last_range_stamp_)
    return false;
  auto& state = frame(history_size_ - 1).state;
  if (std::abs(stamp - state.stamp) > fusion_config_.max_imu_gap ||
      state.world_from_body(2, 2) < .9)
    return false;
  if (!correct_range(state, distance, variance))
    return false;
  last_range_stamp_ = stamp;
  frame(history_size_ - 1).range_distance = distance;
  frame(history_size_ - 1).range_variance = variance;
  return true;
}
bool StateEstimator::correct_range(FusedState& state, double distance, double variance) {
  const double height =
      distance * state.world_from_body(2, 2) - fusion_config_.range_ground_distance;
  const double innovation = height - state.world_from_body(2, 3),
               denominator = state.covariance(2, 2) + variance;
  if (innovation * innovation > 10.828 * denominator)
    return false;
  cv::Vec<double, 9> gain;
  for (int i = 0; i < 9; ++i)
    gain[i] = state.covariance(i, 2) / denominator;
  for (int i = 0; i < 3; ++i) {
    state.world_from_body(i, 3) += gain[i] * innovation;
    state.velocity[i] += gain[i + 3] * innovation;
    state.bias[i] += gain[i + 6] * innovation;
  }
  auto residual = cv::Matx<double, 9, 9>::eye();
  for (int i = 0; i < 9; ++i)
    residual(i, 2) -= gain[i];
  state.covariance = residual * state.covariance * residual.t() + gain * gain.t() * variance;
  return true;
}
FusedState StateEstimator::fused(double now) const {
  if (!history_size_)
    return {};
  auto s = frame(history_size_ - 1).state;
  s.healthy = !fusion_lost_ && std::isfinite(now) && now >= s.stamp &&
              now - s.stamp <= fusion_config_.max_imu_gap &&
              now - s.last_visual <= fusion_config_.max_visual_age;
  for (int i = 0; i < 3; ++i)
    s.healthy &=
        s.covariance(i, i) > 0 && s.covariance(i, i) <= fusion_config_.max_position_variance;
  return s;
}
}  // namespace robotics::perception
