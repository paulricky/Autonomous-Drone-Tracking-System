#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <cv_bridge/cv_bridge.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "flight_interfaces/msg/ground_observation.hpp"
#include "flight_interfaces/msg/vehicle_state.hpp"
#include "stereo_perception/ground_estimator.hpp"
#include "stereo_perception/state_estimator.hpp"
#include "stereo_perception/stereo_pipeline.hpp"
#include "stereo_perception/stereo_synchronizer.hpp"
namespace ep = robotics::perception;
using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
static geometry_msgs::msg::Quaternion quaternion(const cv::Matx33d& r) {
  cv::Vec3d v;
  cv::Rodrigues(r, v);
  double angle = cv::norm(v);
  geometry_msgs::msg::Quaternion q;
  q.w = 1;
  if (angle > 1e-12) {
    double scale = std::sin(angle * .5) / angle;
    q.x = v[0] * scale;
    q.y = v[1] * scale;
    q.z = v[2] * scale;
    q.w = std::cos(angle * .5);
  }
  return q;
}
class PerceptionNode final : public rclcpp::Node {
 public:
  PerceptionNode()
      : Node("stereo_perception"), sync_(declare_parameter("max_pair_delta_s", .005), 4) {
    cv::setNumThreads(1);
    mode_ = declare_parameter("mode", "synthetic");
    expected_left_frame_ = declare_parameter("expected_left_frame_id", "left_camera_optical_frame");
    expected_right_frame_ =
        declare_parameter("expected_right_frame_id", "right_camera_optical_frame");
    if (expected_left_frame_ != "left_camera_optical_frame" ||
        expected_right_frame_ != "right_camera_optical_frame")
      throw std::invalid_argument("invalid stereo optical frame identifiers");
    image_max_age_ = declare_parameter("image_max_age_s", .25);
    ground_timing_uncertainty_ = declare_parameter("ground_timestamp_uncertainty_s", .02);
    if (!std::isfinite(ground_timing_uncertainty_) || ground_timing_uncertainty_ <= 0 ||
        ground_timing_uncertainty_ > .25)
      throw std::invalid_argument("ground timing uncertainty must be a positive bounded estimate");
    if (!std::isfinite(image_max_age_) || image_max_age_ <= 0 || image_max_age_ > 10)
      throw std::invalid_argument("invalid image freshness threshold");
    diagnostic_frame_rate_ = declare_parameter("diagnostic_frame_rate", 5.0);
    if (!std::isfinite(diagnostic_frame_rate_) || diagnostic_frame_rate_ <= 0 ||
        diagnostic_frame_rate_ > 60)
      throw std::invalid_argument("diagnostic_frame_rate must be in (0, 60] Hz");
    double hz = declare_parameter("frame_rate", 10.0);
    declare_parameter("disconnect_after_frames", -1);
    declare_parameter("low_texture_after_frames", -1);
    declare_parameter("drop_every", 0);
    declare_parameter("right_timestamp_offset", 0.0);
    declare_parameter("dynamic_after_s", -1.0);
    declare_parameter("standalone_motion", false);
    declare_parameter("static_obstacle", true);
    declare_parameter("noise_std", 0.0);
    synthetic_offset_ =
        declare_parameter("synthetic_world_origin_offset", std::vector<double>{0, 0, 0});
    if (synthetic_offset_.size() != 3)
      throw std::invalid_argument("synthetic origin requires three values");
    const auto calibration_path = declare_parameter("calibration_file", "");
    calibration_path_ = calibration_path;
    const auto recorded = declare_parameter("recorded_manifest", "");
    const auto output = declare_parameter("results_directory", "");
    const auto initial_position =
        declare_parameter("initial_body_position", std::vector<double>{0, 0, 1});
    const auto translation =
        declare_parameter("body_from_left_optical_translation", std::vector<double>{0, 0, 0});
    const auto rotation_vector =
        declare_parameter("body_from_left_optical_rotation_vector", std::vector<double>{0, 0, 0});
    diagnostic_mode_ = declare_parameter("diagnostic_mode", false);
    mounting_verified_ = declare_parameter("mounting_verified", false);
    if (mode_ == "external" && !mounting_verified_ && !diagnostic_mode_)
      throw std::invalid_argument(
          "measured camera mounting required: set translation, rotation and mounting_verified");
    const auto& mount_translation = translation;
    const auto& mount_rotation = rotation_vector;
    if (initial_position.size() != 3 || mount_translation.size() != 3 ||
        mount_rotation.size() != 3) {
      throw std::invalid_argument("pose parameters must have three SI values");
    }
    for (const auto& values : {initial_position, mount_translation, mount_rotation}) {
      for (double value : values) {
        if (!std::isfinite(value))
          throw std::invalid_argument("non-finite camera/body configuration");
      }
    }
    // Rotation vector is the mounting offset relative to the optical-to-FLU convention.
    body_from_raw_camera_ =
        ep::camera_pose({mount_translation[0], mount_translation[1], mount_translation[2]});
    cv::Matx33d mounting_rotation;
    cv::Rodrigues(cv::Vec3d(mount_rotation[0], mount_rotation[1], mount_rotation[2]),
                  mounting_rotation);
    cv::Matx44d mount = cv::Matx44d::eye();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        mount(i, j) = mounting_rotation(i, j);
    body_from_raw_camera_ = mount * body_from_raw_camera_;
    // Translation is specified in body coordinates, independent of mounting rotation.
    for (int i = 0; i < 3; ++i) {
      body_from_raw_camera_(i, 3) = mount_translation[i];
    }
    if (!std::isfinite(hz) || hz <= 0 || hz > 100)
      throw std::invalid_argument("invalid frame rate");
    ep::SyntheticConfig sc;
    sc.baseline = declare_parameter("synthetic_baseline_m", .16);
    sc.noise_std = get_parameter("noise_std").as_double();
    synthetic_ = std::make_unique<ep::SyntheticStereo>(sc);
    if (mode_ != "synthetic" && mode_ != "recorded" && mode_ != "external")
      throw std::invalid_argument("mode must be synthetic, recorded, or external");
    auto calibration = mode_ == "synthetic" ? synthetic_->calibration()
                                            : ep::StereoCalibration::load(calibration_path);
    const double expected_baseline = declare_parameter("expected_baseline_m", 0.);
    if (expected_baseline > 0)
      calibration.require_baseline(expected_baseline,
                                   declare_parameter("baseline_tolerance_m", 0.));
    if (mode_ == "external" && (calibration.provenance != "OpenCV chessboard stereo calibration" ||
                                calibration.rms_error > 1.0 || calibration.left_rms_error > 1.0 ||
                                calibration.right_rms_error > 1.0))
      throw std::invalid_argument(
          "external perception requires measured, quality-checked stereo calibration");
    cv::Matx44d raw_from_rectified = cv::Matx44d::eye();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        raw_from_rectified(i, j) = calibration.r_left.at<double>(j, i);
    body_from_camera_ = body_from_raw_camera_ * raw_from_rectified;
    const auto initial_rotation =
        declare_parameter("initial_body_rotation_vector", std::vector<double>{0, 0, 0});
    if (initial_rotation.size() != 3)
      throw std::invalid_argument("initial body rotation requires three values");
    for (double v : initial_rotation)
      if (!std::isfinite(v))
        throw std::invalid_argument("invalid initial body rotation");
    cv::Matx33d initial_matrix;
    cv::Rodrigues(cv::Vec3d(initial_rotation[0], initial_rotation[1], initial_rotation[2]),
                  initial_matrix);
    cv::Matx44d initial_body = cv::Matx44d::eye();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        initial_body(i, j) = initial_matrix(i, j);
    for (int i = 0; i < 3; ++i)
      initial_body(i, 3) = initial_position[i];
    estimator_.reset(initial_body * body_from_camera_);
    if (declare_parameter("fusion_enabled", false)) {
      ep::FusionConfig c;
      c.body_from_camera = body_from_camera_;
      c.visual_position_variance = declare_parameter("visual_position_variance", 0.);
      c.visual_attitude_variance = declare_parameter("visual_attitude_variance", 0.);
      c.bias_walk_variance = declare_parameter("bias_walk_variance", 0.);
      c.gyro_bias_walk_variance = declare_parameter("gyro_bias_walk_variance", 0.);
      c.max_position_variance = declare_parameter("max_position_variance", 0.);
      c.max_visual_age = declare_parameter("fusion_max_visual_age", 0.);
      c.max_imu_gap = declare_parameter("fusion_max_imu_gap", 0.);
      c.stationary_acceleration_error = declare_parameter("stationary_acceleration_error", 0.);
      c.stationary_rate = declare_parameter("stationary_rate", 0.);
      c.timestamp_uncertainty = declare_parameter("sensor_timestamp_uncertainty_s", 0.);
      c.range_variance = declare_parameter("range_variance", 0.);
      c.range_ground_distance = declare_parameter("range_ground_distance", 0.);
      estimator_.configure_fusion(c);
    }
    render_position_ = {initial_position[0], initial_position[1], initial_position[2]};
    ep::StereoConfig cfg;
    cfg.num_disparities = 64;
    cfg.max_depth = 10;
    pipeline_ = std::make_unique<ep::StereoPipeline>(calibration, cfg);
    vo_ = std::make_unique<ep::StereoVisualOdometry>(
        calibration.p_left.at<double>(0, 0), calibration.p_left.at<double>(1, 1),
        calibration.p_left.at<double>(0, 2), calibration.p_left.at<double>(1, 2));
    if (mode_ == "recorded") {
      manifest_.open(recorded);
      if (!manifest_)
        throw std::runtime_error("cannot open recorded manifest: " + recorded);
      recorded_root_ = std::filesystem::path(recorded).parent_path();
    }
    if (!output.empty()) {
      std::filesystem::create_directories(output);
      output_ = output;
      metrics_.open(output + "/perception.csv");
      metrics_ << "stamp,frame,rectify_ms,disparity_ms,depth_ms,cloud_ms,vo_ms,estimator_ms,total_"
                  "ms,valid_fraction,depth_mae_m,position_error_m,inliers,valid,rejected_pairs\n";
    }
    auto sensor = rclcpp::SensorDataQoS().keep_last(2);
    left_ = create_publisher<sensor_msgs::msg::Image>("stereo/left/image_raw", sensor);
    right_ = create_publisher<sensor_msgs::msg::Image>("stereo/right/image_raw", sensor);
    rect_left_ = create_publisher<sensor_msgs::msg::Image>("stereo/left/image_rect", sensor);
    rect_right_ = create_publisher<sensor_msgs::msg::Image>("stereo/right/image_rect", sensor);
    disparity_ = create_publisher<sensor_msgs::msg::Image>("stereo/disparity", sensor);
    depth_ = create_publisher<sensor_msgs::msg::Image>("stereo/depth", sensor);
    left_info_ = create_publisher<sensor_msgs::msg::CameraInfo>("stereo/left/camera_info", sensor);
    right_info_ =
        create_publisher<sensor_msgs::msg::CameraInfo>("stereo/right/camera_info", sensor);
    cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        diagnostic_mode_ ? "diagnostics/occupied_points" : "perception/occupied_points", sensor);
    odom_ = create_publisher<nav_msgs::msg::Odometry>(
        diagnostic_mode_ ? "diagnostics/visual_odometry" : "visual_odometry", 10);
    fused_odom_ = create_publisher<nav_msgs::msg::Odometry>(
        diagnostic_mode_ ? "diagnostics/odometry" : "flight/odometry",
        rclcpp::SensorDataQoS().keep_last(2));
    state_ = create_publisher<flight_interfaces::msg::VehicleState>(
        diagnostic_mode_ ? "diagnostics/state_estimate" : "perception/state_estimate", sensor);
    ground_ = create_publisher<flight_interfaces::msg::GroundObservation>(
        diagnostic_mode_ ? "diagnostics/ground" : "perception/ground", sensor);
    diagnostics_ =
        create_publisher<diagnostic_msgs::msg::DiagnosticArray>("perception/diagnostics", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    if (!diagnostic_mode_)
      publish_static(calibration);
    {
      // Image processing must not delay the higher-rate IMU history. Estimator
      // operations alone share this short critical section; OpenCV work does not.
      imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions imu_options;
      imu_options.callback_group = imu_group_;
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          diagnostic_mode_ ? "diagnostics/imu" : "flight/imu", sensor,
          [this](sensor_msgs::msg::Imu::SharedPtr m) {
            if (m->header.frame_id != "base_link")
              return;
            const double stamp = rclcpp::Time(m->header.stamp).seconds();
            if (stamp > now().seconds() || now().seconds() - stamp > .1)
              return;
            std::lock_guard<std::mutex> guard(estimator_mutex_);
            const auto& q = m->orientation;
            const double n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (!std::isfinite(n) || std::abs(n - 1) > 1e-5 ||
                !std::isfinite(m->orientation_covariance[0]) || m->orientation_covariance[0] <= 0)
              return;
            ground_up_ = {2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w),
                          1 - 2 * (q.x * q.x + q.y * q.y)};
            ground_attitude_stamp_ = stamp;
            ep::InertialSample input;
            input.stamp = stamp;
            input.specific_force = {m->linear_acceleration.x, m->linear_acceleration.y,
                                    m->linear_acceleration.z};
            input.angular_velocity = {m->angular_velocity.x, m->angular_velocity.y,
                                      m->angular_velocity.z};
            input.relative_world_from_body = {
                1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w),
                2 * (q.x * q.z + q.y * q.w),     2 * (q.x * q.y + q.z * q.w),
                1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w),
                2 * (q.x * q.z - q.y * q.w),     2 * (q.y * q.z + q.x * q.w),
                1 - 2 * (q.x * q.x + q.y * q.y)};
            input.acceleration_variance = m->linear_acceleration_covariance[0];
            input.attitude_variance = m->orientation_covariance[0];
            input.angular_variance = m->angular_velocity_covariance[0];
            if (estimator_.fusion_enabled()) {
              estimator_.inertial(input);
              publish_fused();
            }
          },
          imu_options);
      if (estimator_.fusion_enabled() && get_parameter("range_variance").as_double() > 0)
        range_sub_ = create_subscription<sensor_msgs::msg::Range>(
            "flight/range", sensor, [this](sensor_msgs::msg::Range::SharedPtr m) {
              std::lock_guard<std::mutex> guard(estimator_mutex_);
              if (m->header.frame_id == "range_down")
                estimator_.range(m->range, rclcpp::Time(m->header.stamp).seconds(),
                                 get_parameter("range_variance").as_double());
            });
    }
    if (mode_ == "synthetic")
      truth_ = create_subscription<flight_interfaces::msg::VehicleState>(
          "state/ground_truth", sensor, [this](flight_interfaces::msg::VehicleState::SharedPtr m) {
            render_position_ = {m->position.x, m->position.y, m->position.z};
          });
    if (mode_ == "synthetic")
      synthetic_pose_ = create_subscription<nav_msgs::msg::Odometry>(
          "simulation/body_pose", sensor, [this](nav_msgs::msg::Odometry::SharedPtr m) {
            const auto& q = m->pose.pose.orientation;
            const double n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (!std::isfinite(n) || std::abs(n - 1) > 1e-5)
              return;
            render_rotation_ = {1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w),
                                2 * (q.x * q.z + q.y * q.w),     2 * (q.x * q.y + q.z * q.w),
                                1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w),
                                2 * (q.x * q.z - q.y * q.w),     2 * (q.y * q.z + q.x * q.w),
                                1 - 2 * (q.x * q.x + q.y * q.y)};
          });
    if (mode_ == "external") {
      left_sub_ = create_subscription<sensor_msgs::msg::Image>(
          "camera/left/image_raw", sensor,
          [this](sensor_msgs::msg::Image::SharedPtr m) { receive(m, true); });
      right_sub_ = create_subscription<sensor_msgs::msg::Image>(
          "camera/right/image_raw", sensor,
          [this](sensor_msgs::msg::Image::SharedPtr m) { receive(m, false); });
    }
    start_ = now().seconds();
    last_received_ = start_;
    timer_ = create_wall_timer(std::chrono::duration<double>(1 / hz), [this] { tick(); });
    RCLCPP_INFO(
        get_logger(),
        "source=%s; localization=stereo PnP + native state estimator; hardware_output=disabled",
        mode_.c_str());
  }

 private:
  void receive(const sensor_msgs::msg::Image::SharedPtr& m, bool left) {
    if (m->header.frame_id != (left ? expected_left_frame_ : expected_right_frame_)) {
      diagnostic(2, "camera frame id mismatch");
      return;
    }
    double stamp = rclcpp::Time(m->header.stamp).seconds();
    if (now().seconds() - stamp > image_max_age_ || stamp > now().seconds() + .01) {
      diagnostic(2, "stale or future image");
      return;
    }
    try {
      enqueue(cv_bridge::toCvCopy(m, "mono8")->image, stamp, left);
    } catch (const std::exception& e) {
      diagnostic(2, e.what());
    }
  }
  void enqueue(const cv::Mat& image, double stamp, bool left) {
    auto& buffer = left ? left_buffer_ : right_buffer_;
    auto seq = sequence_++;
    buffer[seq] = {image, stamp};
    if (left)
      sync_.push_left({seq, stamp});
    else
      sync_.push_right({seq, stamp});
    while (buffer.size() > 4)
      buffer.erase(buffer.begin());
    auto pair = sync_.pop_pair(now().seconds(), image_max_age_);
    if (!pair)
      return;
    auto l = left_buffer_.find(pair->left.sequence), r = right_buffer_.find(pair->right.sequence);
    if (l == left_buffer_.end() || r == right_buffer_.end()) {
      diagnostic(2, "missing synchronized image payload");
      return;
    }
    auto li = l->second.first, ri = r->second.first;
    const double time = l->second.second;
    last_pair_delta_ = pair->timestamp_delta_seconds;
    left_buffer_.erase(left_buffer_.begin(), std::next(l));
    right_buffer_.erase(right_buffer_.begin(), std::next(r));
    last_received_ = now().seconds();
    process(li, ri, time);
  }
  void tick() {
    if (mode_ == "external") {
      if (now().seconds() - last_received_ > 2 * image_max_age_) {
        diagnostic(2, "camera image timeout");
        flight_interfaces::msg::GroundObservation unavailable;
        unavailable.header.stamp = now();
        unavailable.header.frame_id = "base_link";
        unavailable.detail = "ground unavailable: camera image timeout";
        ground_->publish(unavailable);
      }
      return;
    }
    const int disconnect = get_parameter("disconnect_after_frames").as_int();
    if (disconnect >= 0 && frames_ >= std::size_t(disconnect)) {
      diagnostic(2, "camera disconnected");
      return;
    }
    auto stamp = now();
    cv::Mat left, right;
    if (mode_ == "recorded") {
      if (!recorded_pending_) {
        if (!(manifest_ >> pending_recorded_stamp_ >> pending_left_path_ >> pending_right_path_)) {
          diagnostic(2, "recorded sequence exhausted");
          return;
        }
        if (!std::isfinite(pending_recorded_stamp_) || pending_recorded_stamp_ < 0 ||
            (recorded_initialized_ && pending_recorded_stamp_ <= last_recorded_stamp_)) {
          throw std::runtime_error("invalid or non-monotonic recorded timestamp");
        }
        if (!recorded_initialized_) {
          recorded_epoch_ = pending_recorded_stamp_;
          replay_epoch_ = now().seconds();
          recorded_initialized_ = true;
        }
        recorded_pending_ = true;
      }
      const double observation_time = replay_epoch_ + pending_recorded_stamp_ - recorded_epoch_;
      if (now().seconds() < observation_time)
        return;
      stamp = rclcpp::Time(static_cast<int64_t>(observation_time * 1e9));
      last_recorded_stamp_ = pending_recorded_stamp_;
      recorded_pending_ = false;
      left = cv::imread((recorded_root_ / pending_left_path_).string(), cv::IMREAD_GRAYSCALE);
      right = cv::imread((recorded_root_ / pending_right_path_).string(), cv::IMREAD_GRAYSCALE);
      if (left.empty() || right.empty())
        throw std::runtime_error("missing recorded stereo image");
      gt_depth_.release();
    } else {
      if (get_parameter("standalone_motion").as_bool()) {
        double t = stamp.seconds() - start_;
        render_position_ = {.2 * std::sin(.3 * t), .1 * std::sin(.4 * t),
                            1 + .05 * std::sin(.2 * t)};
      }
      std::vector<ep::SceneBox> boxes;
      if (get_parameter("static_obstacle").as_bool())
        boxes.push_back({{2.5, -.4, 0}, {2.9, .4, 2.0}});
      double dynamic = get_parameter("dynamic_after_s").as_double();
      if (dynamic >= 0 && stamp.seconds() - start_ >= dynamic)
        boxes.push_back({{3.3, -2.0, .6}, {3.55, 2.0, 1.5}});
      int low = get_parameter("low_texture_after_frames").as_int();
      cv::Matx44d render_body = cv::Matx44d::eye();
      for (int i = 0; i < 3; ++i)
        render_body(i, 3) = render_position_[i] + synthetic_offset_[i];
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
          render_body(i, j) = render_rotation_(i, j);
      auto frame = synthetic_->render_pose(stamp.seconds(), render_body * body_from_raw_camera_,
                                           boxes, low >= 0 && frames_ >= std::size_t(low));
      left = frame.left;
      right = frame.right;
      gt_depth_ = frame.ground_truth_depth;
    }
    ++frames_;
    int drop = get_parameter("drop_every").as_int();
    if (drop > 0 && frames_ % drop == 0) {
      diagnostic(1, "configured stereo frame drop");
      return;
    }
    publish_image(left, "mono8", stamp, "left_camera_optical_frame", left_);
    publish_image(right, "mono8", stamp, "right_camera_optical_frame", right_);
    enqueue(left, stamp.seconds(), true);
    enqueue(right, stamp.seconds() + get_parameter("right_timestamp_offset").as_double(), false);
  }
  void process(const cv::Mat& left, const cv::Mat& right, double time) {
    auto begin = Clock::now();
    auto d = pipeline_->process(left, right);
    bool attitude_valid;
    cv::Vec3d up;
    {
      std::lock_guard<std::mutex> guard(estimator_mutex_);
      attitude_valid = ground_attitude_stamp_ > 0 && std::abs(time - ground_attitude_stamp_) <= .1;
      up = ground_up_;
    }
    const auto& calibration = pipeline_->calibration();
    const auto plane = ground_estimator_.estimate(d.depth, calibration.p_left, body_from_camera_,
                                                  attitude_valid ? up : cv::Vec3d(0, 0, 1),
                                                  std::abs(calibration.p_right.at<double>(0, 3)),
                                                  ground_timing_uncertainty_ + last_pair_delta_);
    flight_interfaces::msg::GroundObservation ground;
    ground.header.stamp = rclcpp::Time(static_cast<int64_t>(time * 1e9));
    ground.header.frame_id = "base_link";
    ground.valid = plane.valid;
    ground.attitude_valid = attitude_valid;
    ground.mounting_verified = mounting_verified_;
    ground.normal.x = plane.normal[0];
    ground.normal.y = plane.normal[1];
    ground.normal.z = plane.normal[2];
    ground.vertical_distance_m = plane.distance;
    ground.variance_m2 = plane.variance;
    ground.inlier_fraction = plane.inlier_fraction;
    ground.samples = plane.samples;
    ground.detail = plane.detail +
                    (attitude_valid ? "; current IMU gravity"
                                    : "; nominal body-up only, IMU attitude unavailable") +
                    (mounting_verified_ ? "; mounting verified"
                                        : "; provisional mounting, not eligible for control");
    ground_->publish(ground);
    auto result = vo_->update(d.rectified_left, d.depth, time);
    last_vo_inliers_ = result.inliers;
    last_vo_reprojection_error_ = result.reprojection_error;
    auto estimation_begin = Clock::now();
    ep::EstimatedState state;
    bool fusion_healthy;
    {
      std::lock_guard<std::mutex> guard(estimator_mutex_);
      state = estimator_.update(result, time);
      fusion_healthy = !estimator_.fusion_enabled() || estimator_.fused(now().seconds()).healthy;
    }
    double estimator_ms = ms(estimation_begin);
    rclcpp::Time stamp(static_cast<int64_t>(time * 1e9));
    bool valid = state.usable(now().seconds()) && fusion_healthy;
    // Image diagnostics never determine perception/control cadence. Use monotonic time so
    // ROS clock adjustments cannot trigger bursts, and copy only requested products.
    if (begin >= next_diagnostic_frame_) {
      next_diagnostic_frame_ =
          begin + std::chrono::duration_cast<Clock::duration>(
                      std::chrono::duration<double>(1 / diagnostic_frame_rate_));
      publish_image(d.rectified_left, "mono8", stamp, "left_camera_rectified_frame", rect_left_);
      publish_image(d.rectified_right, "mono8", stamp, "right_camera_rectified_frame", rect_right_);
      publish_image(d.disparity, "32FC1", stamp, "left_camera_rectified_frame", disparity_);
      publish_image(d.depth, "32FC1", stamp, "left_camera_rectified_frame", depth_);
      publish_info(stamp);
    }
    publish_state(state, stamp, valid);
    double cloud_ms{};
    if (valid && cloud_->get_subscription_count() > 0) {
      auto points = pipeline_->point_cloud(d, 4, &cloud_ms);
      publish_cloud(points, state.world_from_camera, stamp, plane, up, attitude_valid);
    }
    double valid_fraction = cv::countNonZero(d.valid_mask) / double(d.valid_mask.total()), mae = 0,
           pose_error = 0;
    if (!gt_depth_.empty()) {
      cv::Mat diff;
      cv::absdiff(d.depth, gt_depth_, diff);
      mae = cv::mean(diff, d.valid_mask)[0];
      cv::Vec3d estimated(state.world_from_camera(0, 3), state.world_from_camera(1, 3),
                          state.world_from_camera(2, 3));
      pose_error = cv::norm(estimated - render_position_);
    }
    if (metrics_) {
      metrics_ << std::setprecision(15) << time << ',' << frames_ << ',' << d.rectify_ms << ','
               << d.disparity_ms << ',' << d.depth_ms << ',' << cloud_ms << ','
               << result.processing_ms << ',' << estimator_ms << ',' << ms(begin) << ','
               << valid_fraction << ',' << mae << ',' << pose_error << ',' << result.inliers << ','
               << valid << ',' << sync_.stats().rejected << '\n';
      metrics_.flush();
    }
    if (!output_.empty() && !saved_) {
      cv::imwrite(output_ + "/left.png", left);
      cv::imwrite(output_ + "/right.png", right);
      cv::Mat disp;
      d.disparity.convertTo(disp, CV_8U, 4);
      cv::imwrite(output_ + "/disparity.png", disp);
      saved_ = true;
    }
    last_processed_stamp_ = time;
    last_valid_fraction_ = valid_fraction;
    last_processing_ms_ = ms(begin);
    last_rectify_ms_ = d.rectify_ms;
    last_disparity_ms_ = d.disparity_ms;
    last_depth_ms_ = d.depth_ms;
    last_cloud_ms_ = cloud_ms;
    last_vo_ms_ = result.processing_ms;
    ++processed_frames_;
    const double rate_window = std::chrono::duration<double>(begin - rate_epoch_).count();
    if (rate_window >= 1) {
      processing_rate_ = (processed_frames_ - rate_frames_) / rate_window;
      rate_frames_ = processed_frames_;
      rate_epoch_ = begin;
    }
    diagnostic(valid ? 0 : 1, valid                    ? "tracking"
                              : result.failure.empty() ? "localization invalid; reset required"
                                                       : result.failure);
  }
  template <class P>
  void publish_image(const cv::Mat& m, const std::string& encoding, const rclcpp::Time& s,
                     const std::string& frame, const P& p) {
    if (p->get_subscription_count() == 0)
      return;
    std_msgs::msg::Header h;
    h.stamp = s;
    h.frame_id = frame;
    p->publish(*cv_bridge::CvImage(h, encoding, m).toImageMsg());
  }
  void publish_info(const rclcpp::Time& s) {
    const auto& c = pipeline_->calibration();
    for (int eye = 0; eye < 2; ++eye) {
      if ((eye ? right_info_ : left_info_)->get_subscription_count() == 0)
        continue;
      sensor_msgs::msg::CameraInfo m;
      m.header.stamp = s;
      m.header.frame_id = eye ? "right_camera_optical_frame" : "left_camera_optical_frame";
      m.width = c.image_size.width;
      m.height = c.image_size.height;
      m.distortion_model = "plumb_bob";
      const cv::Mat &k = eye ? c.k_right : c.k_left, &r = eye ? c.r_right : c.r_left,
                    &p = eye ? c.p_right : c.p_left, &d = eye ? c.d_right : c.d_left;
      std::copy_n(k.ptr<double>(), 9, m.k.begin());
      std::copy_n(r.ptr<double>(), 9, m.r.begin());
      std::copy_n(p.ptr<double>(), 12, m.p.begin());
      m.d.assign(d.ptr<double>(), d.ptr<double>() + d.total());
      (eye ? right_info_ : left_info_)->publish(m);
    }
  }
  void publish_cloud(const std::vector<cv::Point3f>& points, const cv::Matx44d& pose,
                     const rclcpp::Time& s, const ep::GroundEstimate& plane, const cv::Vec3d& up,
                     bool attitude_valid) {
    sensor_msgs::msg::PointCloud2 m;
    m.header.stamp = s;
    m.header.frame_id = "map";
    sensor_msgs::PointCloud2Modifier mod(m);
    mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                             sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                             sensor_msgs::msg::PointField::FLOAT32, "ground", 1,
                             sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    sensor_msgs::PointCloud2Iterator<float> support(m, "ground");
    for (const auto& p : points) {
      auto q = pose * cv::Vec4d(p.x, p.y, p.z, 1);
      *x = q[0];
      *y = q[1];
      *z = q[2];
      const auto body = body_from_camera_ * cv::Vec4d(p.x, p.y, p.z, 1);
      const cv::Vec3d body_point(body[0], body[1], body[2]);
      *support = plane.valid && attitude_valid && mounting_verified_ &&
                         std::abs(plane.normal.dot(body_point) +
                                  plane.distance * plane.normal.dot(up)) <= .025
                     ? 1.f
                     : 0.f;
      ++x;
      ++y;
      ++z;
      ++support;
    }
    cloud_->publish(m);
  }
  void publish_state(const ep::EstimatedState& s, const rclcpp::Time& stamp, bool valid) {
    if (estimator_.fusion_enabled())
      return;  // The fused state is the only physical state authority.
    const cv::Matx44d world_from_body = s.world_from_camera * body_from_camera_.inv();
    const cv::Vec3d body_position(world_from_body(0, 3), world_from_body(1, 3),
                                  world_from_body(2, 3));
    if (previous_body_stamp_ > 0 && stamp.seconds() > previous_body_stamp_ && valid) {
      const double dt = stamp.seconds() - previous_body_stamp_;
      const double alpha = dt / (.15 + dt);
      body_velocity_ =
          (1 - alpha) * body_velocity_ + alpha * (body_position - previous_body_position_) / dt;
    }
    previous_body_position_ = body_position;
    previous_body_stamp_ = stamp.seconds();
    flight_interfaces::msg::VehicleState m;
    m.header.stamp = stamp;
    m.header.frame_id = "map";
    m.position.x = body_position[0];
    m.position.y = body_position[1];
    m.position.z = body_position[2];
    m.velocity.x = body_velocity_[0];
    m.velocity.y = body_velocity_[1];
    m.velocity.z = body_velocity_[2];
    m.valid = valid;
    m.ground_truth = false;
    state_->publish(m);
    cv::Matx33d rotation;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        rotation(i, j) = world_from_body(i, j);
      }
    nav_msgs::msg::Odometry o;
    o.header = m.header;
    o.child_frame_id = "base_link";
    o.pose.pose.position = m.position;
    o.pose.pose.orientation = quaternion(rotation);
    const auto local_velocity = rotation.t() * body_velocity_;
    o.twist.twist.linear.x = local_velocity[0];
    o.twist.twist.linear.y = local_velocity[1];
    o.twist.twist.linear.z = local_velocity[2];
    // No measured VO noise model exists. This project uses a negative sentinel;
    // it is NOT a valid Odometry covariance or a flight-estimator input.
    o.pose.covariance[0] = -1;
    o.twist.covariance[0] = -1;
    odom_->publish(o);
    geometry_msgs::msg::TransformStamped t;
    t.header = m.header;
    t.header.frame_id = "odom";
    t.child_frame_id = "base_link";
    t.transform.translation.x = m.position.x;
    t.transform.translation.y = m.position.y;
    t.transform.translation.z = m.position.z;
    t.transform.rotation = o.pose.pose.orientation;
    if (!diagnostic_mode_)
      tf_->sendTransform(t);
  }
  void publish_fused() {
    const auto s = estimator_.fused(now().seconds());
    if (!s.initialized)
      return;
    nav_msgs::msg::Odometry o;
    o.header.stamp = rclcpp::Time(static_cast<std::int64_t>(s.stamp * 1e9));
    o.header.frame_id = "map";
    o.child_frame_id = "base_link";
    o.pose.pose.position.x = s.world_from_body(0, 3);
    o.pose.pose.position.y = s.world_from_body(1, 3);
    o.pose.pose.position.z = s.world_from_body(2, 3);
    cv::Matx33d rotation;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        rotation(i, j) = s.world_from_body(i, j);
    o.pose.pose.orientation = quaternion(rotation);
    const auto velocity = rotation.t() * s.velocity;
    o.twist.twist.linear.x = velocity[0];
    o.twist.twist.linear.y = velocity[1];
    o.twist.twist.linear.z = velocity[2];
    o.twist.twist.angular.x = s.angular_velocity[0];
    o.twist.twist.angular.y = s.angular_velocity[1];
    o.twist.twist.angular.z = s.angular_velocity[2];
    cv::Matx33d world_velocity_covariance;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        world_velocity_covariance(i, j) = s.covariance(i + 3, j + 3);
    const auto body_velocity_covariance = rotation.t() * world_velocity_covariance * rotation;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        o.pose.covariance[6 * i + j] = s.covariance(i, j);
        o.twist.covariance[6 * i + j] = body_velocity_covariance(i, j);
      }
      o.pose.covariance[6 * (i + 3) + (i + 3)] = s.attitude_variance;
      o.twist.covariance[6 * (i + 3) + (i + 3)] = s.angular_variance;
    }
    if (!s.healthy)
      o.pose.covariance[0] = -1;
    fused_odom_->publish(o);
    odom_->publish(o);
    flight_interfaces::msg::VehicleState state;
    state.header = o.header;
    state.position = o.pose.pose.position;
    state.velocity.x = s.velocity[0];
    state.velocity.y = s.velocity[1];
    state.velocity.z = s.velocity[2];
    state.valid = s.healthy;
    state.ground_truth = false;
    state_->publish(state);
    if (s.healthy) {
      geometry_msgs::msg::TransformStamped t;
      t.header = o.header;
      t.header.frame_id = "odom";
      t.child_frame_id = "base_link";
      t.transform.translation.x = state.position.x;
      t.transform.translation.y = state.position.y;
      t.transform.translation.z = state.position.z;
      t.transform.rotation = o.pose.pose.orientation;
      if (!diagnostic_mode_)
        tf_->sendTransform(t);
    }
  }
  void publish_static(const ep::StereoCalibration& calibration) {
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    auto add = [&](std::string parent, std::string child, cv::Vec3d p, cv::Matx33d r) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = now();
      t.header.frame_id = parent;
      t.child_frame_id = child;
      t.transform.translation.x = p[0];
      t.transform.translation.y = p[1];
      t.transform.translation.z = p[2];
      t.transform.rotation = quaternion(r);
      transforms.push_back(t);
    };
    auto identity = cv::Matx33d::eye();
    add("map", "odom", {}, identity);
    cv::Matx33d optical(0, 0, 1, -1, 0, 0, 0, -1, 0);
    cv::Matx44d right_from_left = cv::Matx44d::eye();
    for (int i = 0; i < 3; ++i) {
      right_from_left(i, 3) = calibration.translation.at<double>(i);
      for (int j = 0; j < 3; ++j)
        right_from_left(i, j) = calibration.rotation.at<double>(i, j);
    }
    const cv::Matx44d right_pose = body_from_raw_camera_ * right_from_left.inv();
    for (int eye = 0; eye < 2; ++eye) {
      const auto pose = eye ? right_pose : body_from_raw_camera_;
      cv::Matx33d rotation, rectified;
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
          rotation(i, j) = pose(i, j);
          rectified(i, j) = (eye ? calibration.r_right : calibration.r_left).at<double>(j, i);
        }
      const std::string side = eye ? "right" : "left";
      add("base_link", side + "_camera_link", {pose(0, 3), pose(1, 3), pose(2, 3)},
          rotation * optical.t());
      add(side + "_camera_optical_frame", side + "_camera_rectified_frame", {}, rectified);
    }
    add("left_camera_link", "left_camera_optical_frame", {}, optical);
    add("right_camera_link", "right_camera_optical_frame", {}, optical);
    static_tf_->sendTransform(transforms);
  }
  void diagnostic(int level, const std::string& message) {
    if (diagnostics_->get_subscription_count() == 0)
      return;
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "stereo_perception";
    s.hardware_id = mode_;
    s.level = level;
    s.message = message;
    diagnostic_msgs::msg::KeyValue v;
    v.key = "source";
    v.value = mode_ + "; stereo PnP localization; no ground-truth estimator input";
    s.values.push_back(v);
    v.key = "rejected_pairs";
    v.value = std::to_string(sync_.stats().rejected);
    s.values.push_back(v);
    v.key = "vo_inliers";
    v.value = std::to_string(last_vo_inliers_);
    s.values.push_back(v);
    v.key = "vo_reprojection_rms_pixels";
    v.value = std::to_string(last_vo_reprojection_error_);
    s.values.push_back(v);
    v.key = "pose_covariance";
    v.value = estimator_.fusion_enabled()
                  ? "fused covariance: see flight/odometry"
                  : "unmeasured; VO covariance invalid for physical control";
    s.values.push_back(v);
    auto add = [&](const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = value;
      s.values.push_back(item);
    };
    add("operating_mode", diagnostic_mode_ ? "non-actuating calibrated diagnostics" : "production");
    add("mounting_verified", mounting_verified_ ? "true" : "false");
    add("state_topic",
        diagnostic_mode_ ? "diagnostics/state_estimate" : "perception/state_estimate");
    {
      std::lock_guard<std::mutex> guard(estimator_mutex_);
      add("fusion_status", estimator_.fusion_enabled() ? estimator_.fusion_status()
                                                       : "disabled; visual diagnostics only");
    }
    const bool observed = processed_frames_ > 0;
    auto measurement = [&](double value) {
      return observed ? std::to_string(value) : std::string("unavailable");
    };
    add("processed_frames", std::to_string(processed_frames_));
    add("processing_rate_hz", measurement(processing_rate_));
    add("last_observation_stamp_s", measurement(last_processed_stamp_));
    add("observation_age_s", measurement(now().seconds() - last_processed_stamp_));
    add("host_receipt_pair_skew_s", measurement(last_pair_delta_));
    add("processing_latency_ms", measurement(last_processing_ms_));
    add("rectification_ms", measurement(last_rectify_ms_));
    add("disparity_ms", measurement(last_disparity_ms_));
    add("depth_ms", measurement(last_depth_ms_));
    add("cloud_ms", measurement(last_cloud_ms_));
    add("visual_odometry_ms", measurement(last_vo_ms_));
    add("valid_depth_fraction", measurement(last_valid_fraction_));
    add("pair_queue_overflows", std::to_string(sync_.stats().queue_overflow));
    add("stale_pair_rejections", std::to_string(sync_.stats().stale));
    add("non_monotonic_rejections", std::to_string(sync_.stats().non_monotonic));
    add("timestamp_provenance",
        mode_ == "external"    ? "host receipt; exposure synchronization unverified"
        : mode_ == "synthetic" ? "synthetic timestamps; simulated evidence"
                               : "recorded replay; physical source evidence unverified");
    const auto& calibration = pipeline_->calibration();
    add("calibration_file", mode_ == "synthetic" ? "synthetic" : calibration_path_);
    add("calibration_revision", calibration.calibration_revision.empty()
                                    ? "unavailable: legacy or synthetic calibration"
                                    : calibration.calibration_revision);
    add("calibration_status", mode_ == "synthetic" ? "synthetic; not physical evidence"
                                                   : "loaded and geometry validated");
    add("left_camera_id", calibration.left_camera_id);
    add("right_camera_id", calibration.right_camera_id);
    add("calibration_width", std::to_string(calibration.image_size.width));
    add("calibration_height", std::to_string(calibration.image_size.height));
    add("estimated_baseline_m", std::to_string(calibration.baseline()));
    add("calibration_acquisition_fps", calibration.acquisition_fps > 0
                                           ? std::to_string(calibration.acquisition_fps)
                                           : "unverified: legacy or synthetic calibration");
    add("calibration_pixel_format", calibration.pixel_format.empty()
                                        ? "unverified: legacy or synthetic calibration"
                                        : calibration.pixel_format);
    add("sensing_limit", "forward stereo only; unseen maneuvering/braking volume remains unknown");
    if (level != 0)
      add("corrective_action",
          "inspect stereo preview, pairing skew, coverage and calibration; "
          "restore fresh observations before repeating localization checks");
    a.status.push_back(s);
    diagnostics_->publish(a);
  }
  std::string mode_, output_, expected_left_frame_, expected_right_frame_;
  std::unique_ptr<ep::SyntheticStereo> synthetic_;
  std::unique_ptr<ep::StereoPipeline> pipeline_;
  std::unique_ptr<ep::StereoVisualOdometry> vo_;
  ep::StateEstimator estimator_;
  std::mutex estimator_mutex_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  ep::GroundEstimator ground_estimator_;
  cv::Vec3d ground_up_{0, 0, 1};
  double ground_attitude_stamp_{}, ground_timing_uncertainty_{};
  ep::StereoSynchronizer sync_;
  std::map<std::uint64_t, std::pair<cv::Mat, double>> left_buffer_, right_buffer_;
  std::uint64_t sequence_{};
  std::size_t frames_{};
  int last_vo_inliers_{};
  double last_vo_reprojection_error_{};
  std::string calibration_path_;
  std::size_t processed_frames_{}, rate_frames_{};
  Clock::time_point next_diagnostic_frame_{}, rate_epoch_{Clock::now()};
  double diagnostic_frame_rate_{}, processing_rate_{}, last_processed_stamp_{}, last_pair_delta_{};
  double last_processing_ms_{}, last_rectify_ms_{}, last_disparity_ms_{}, last_depth_ms_{};
  double last_cloud_ms_{}, last_vo_ms_{}, last_valid_fraction_{};
  bool saved_{}, diagnostic_mode_{}, mounting_verified_{};
  double start_{}, last_received_{}, last_recorded_stamp_{};
  double image_max_age_{};
  double pending_recorded_stamp_{}, recorded_epoch_{}, replay_epoch_{};
  bool recorded_pending_{}, recorded_initialized_{};
  std::filesystem::path recorded_root_;
  std::string pending_left_path_, pending_right_path_;
  cv::Vec3d render_position_{0, 0, 1};
  cv::Matx33d render_rotation_{cv::Matx33d::eye()};
  std::vector<double> synthetic_offset_;
  cv::Matx44d body_from_camera_{cv::Matx44d::eye()}, body_from_raw_camera_{cv::Matx44d::eye()};
  cv::Vec3d previous_body_position_{}, body_velocity_{};
  double previous_body_stamp_{};
  cv::Mat gt_depth_;
  std::ifstream manifest_;
  std::ofstream metrics_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_, right_, rect_left_, rect_right_,
      disparity_, depth_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_, right_info_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_, fused_odom_;
  rclcpp::Publisher<flight_interfaces::msg::VehicleState>::SharedPtr state_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<flight_interfaces::msg::GroundObservation>::SharedPtr ground_;
  rclcpp::Subscription<flight_interfaces::msg::VehicleState>::SharedPtr truth_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr synthetic_pose_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_sub_, right_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
    auto node = std::make_shared<PerceptionNode>();
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("stereo_perception"), "%s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
}
