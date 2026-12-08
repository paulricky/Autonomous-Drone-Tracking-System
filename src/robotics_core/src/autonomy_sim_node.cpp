#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <numeric>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "flight_interfaces/action/navigate_to_pose.hpp"
#include "flight_interfaces/msg/control_command.hpp"
#include "flight_interfaces/msg/ground_observation.hpp"
#include "flight_interfaces/msg/planner_status.hpp"
#include "flight_interfaces/msg/timed_trajectory.hpp"
#include "flight_interfaces/msg/vehicle_state.hpp"
#include "robotics_core/bspline.hpp"
#include "robotics_core/command_gate.hpp"
#include "robotics_core/dynamics.hpp"
#include "robotics_core/ego_optimizer.hpp"
#include "robotics_core/forward_motion.hpp"
#include "robotics_core/kinodynamic_astar.hpp"
#include "robotics_core/trajectory_tracker.hpp"

using namespace std::chrono_literals;
namespace nav = robotics::navigation;
struct RunningMetric {
  std::size_t count{}, misses{};
  double sum{}, maximum{};
  void add(double value) {
    ++count;
    sum += value;
    maximum = std::max(maximum, value);
    misses += value > 20.;
  }
  double mean() const {
    return count ? sum / count : 0.;
  }
};
static nav::Vec3 vec(const geometry_msgs::msg::Vector3& v) {
  return {v.x, v.y, v.z};
}
static nav::Vec3 point(const geometry_msgs::msg::Point& v) {
  return {v.x, v.y, v.z};
}
static void set(geometry_msgs::msg::Vector3& v, const nav::Vec3& a) {
  v.x = a[0];
  v.y = a[1];
  v.z = a[2];
}
static void set(geometry_msgs::msg::Point& v, const nav::Vec3& a) {
  v.x = a[0];
  v.y = a[1];
  v.z = a[2];
}

#ifndef ROBOTICS_PHYSICAL
class SimulatorNode final : public rclcpp::Node {
 public:
  SimulatorNode()
      : Node("simulated_drone"),
        sim_({{{0, 0, 1}}, {{0, 0, 0}}, 0}, {.02, 1.5, 2, .002, .003, .04, 7}) {
    RCLCPP_INFO(get_logger(), "simulated drone initialized; hardware output absent");
    command_ = create_subscription<flight_interfaces::msg::ControlCommand>(
        "control/acceleration", rclcpp::QoS(1).best_effort(),
        [this](flight_interfaces::msg::ControlCommand::SharedPtr m) { accept_command(*m); });
    truth_ = create_publisher<flight_interfaces::msg::VehicleState>("state/ground_truth", 10);
    estimate_ = create_publisher<flight_interfaces::msg::VehicleState>("state/estimate",
                                                                       rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this] { tick(); });
  }

 private:
  void accept_command(const flight_interfaces::msg::ControlCommand& m) {
    const auto stamp = rclcpp::Time(m.header.stamp);
    const auto acceleration = vec(m.acceleration);
    robotics::control::CommandSample sample{stamp.seconds(), m.trajectory_id, acceleration,
                                            m.braking, m.header.frame_id};
    std::lock_guard<std::mutex> l(mu_);
    if (!gate_.check_common(sample, now().seconds()).empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "rejected invalid or stale simulated control command");
      return;
    }
    gate_.commit(sample);
    acceleration_ = acceleration;
    braking_ = m.braking;
    last_command_ = now();
  }
  void tick() {
    nav::Vec3 a{};
    {
      std::lock_guard<std::mutex> l(mu_);
      if ((now() - last_command_).seconds() < .15 && !braking_)
        a = acceleration_;
      else {
        const auto v = sim_.ground_truth().velocity;
        const double speed = nav::norm(v);
        if (speed > 1e-6)
          a = nav::mul(v, -std::min(2., speed / .02) / speed);
      }
    }
    const auto& gt = sim_.step(a);
    const auto est = sim_.estimated_state();
    publish(gt, true, truth_);
    publish(est, false, estimate_);
  }
  void publish(const nav::PlanningState& s, bool gt,
               const rclcpp::Publisher<flight_interfaces::msg::VehicleState>::SharedPtr& p) {
    flight_interfaces::msg::VehicleState m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    set(m.position, s.position);
    set(m.velocity, s.velocity);
    m.valid = true;
    m.ground_truth = gt;
    p->publish(m);
  }
  nav::DoubleIntegrator sim_;
  nav::Vec3 acceleration_{};
  bool braking_{};
  robotics::control::CommandGate gate_;
  std::mutex mu_;
  rclcpp::Time last_command_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<flight_interfaces::msg::ControlCommand>::SharedPtr command_;
  rclcpp::Publisher<flight_interfaces::msg::VehicleState>::SharedPtr truth_, estimate_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif

class AutonomyNode final : public rclcpp::Node {
  using Navigate = flight_interfaces::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Navigate>;

 public:
  AutonomyNode()
      : Node("autonomy_pipeline"),
        map_({-1, -2, 0}, {7, 2, 3}, .25, nav::Occupancy::kFree),
        tracker_({4, 2.8, 2, 2, .25}) {
    RCLCPP_INFO(get_logger(), "initializing native autonomy pipeline");
    declare_parameter("scenario", "static");
    declare_parameter("goal_x", 5.0);
    declare_parameter("goal_y", 0.0);
    declare_parameter("goal_z", 1.0);
    declare_parameter("auto_start", true);
    declare_parameter("state_topic", "state/estimate");
    declare_parameter("use_perception_map", false);
    declare_parameter("minimum_map_updates", 3);
    declare_parameter("unknown_is_free", false);
    declare_parameter("state_timeout", .25);
    declare_parameter("primitive_duration", .5);
    declare_parameter("velocity_resolution", .5);
    declare_parameter("max_velocity", 1.5);
    declare_parameter("max_acceleration", 1.0);
    declare_parameter("planning_timeout", 5.0);
    declare_parameter("goal_position_tolerance", .35);
    declare_parameter("goal_velocity_tolerance", .55);
    declare_parameter("trajectory_expiration_grace", 2.0);
    declare_parameter("replan_position_error", 1.0);
    declare_parameter("tracking_kp", 4.0);
    declare_parameter("tracking_kd", 2.8);
    declare_parameter("tracking_ki", 0.);
    declare_parameter("tracking_integral_limit", 0.);
    tracker_ = robotics::control::TrajectoryTracker(
        {get_parameter("tracking_kp").as_double(), get_parameter("tracking_kd").as_double(),
         get_parameter("max_acceleration").as_double(), 2,
         get_parameter("state_timeout").as_double(), get_parameter("tracking_ki").as_double(),
         get_parameter("tracking_integral_limit").as_double()});
    declare_parameter("hardware_output_enabled", false);
    declare_parameter("simulate_vehicle", true);
    declare_parameter("system_mode", "simulation");
    if (get_parameter("hardware_output_enabled").as_bool())
      throw std::runtime_error("physical hardware output is unavailable in this build");
    const auto system_mode = get_parameter("system_mode").as_string();
    if (system_mode != "simulation" && system_mode != "hardware_read_only" &&
        system_mode != "physical")
      throw std::invalid_argument("unsupported system mode");
    if (system_mode != "simulation" &&
        (get_parameter("simulate_vehicle").as_bool() || get_parameter("auto_start").as_bool()))
      throw std::invalid_argument("hardware read-only mode forbids simulator and automatic goals");
#ifdef ROBOTICS_PHYSICAL
    if (system_mode != "physical" || !get_parameter("use_perception_map").as_bool() ||
        get_parameter("unknown_is_free").as_bool())
      throw std::invalid_argument(
          "physical navigation requires real perception and unknown-space exclusion");
#endif
    declare_parameter("vehicle_clearance_m", .5);
    declare_parameter("braking_acceleration_mps2", 1.0);
    declare_parameter("map_observation_lifetime_s", .5);
    forward_only_ = declare_parameter("forward_only", false);
    max_yaw_rate_ = declare_parameter("max_yaw_rate", .5);
    heading_tolerance_ = declare_parameter("heading_tolerance", .08);
    stop_speed_ = declare_parameter("stop_speed", .03);
    max_jerk_ = declare_parameter("max_jerk", 2.);
    latency_ = declare_parameter("actuation_latency_s", 0.);
    localization_margin_ = declare_parameter("localization_margin_m", 0.);
    takeoff_height_ = declare_parameter("takeoff_height", 0.);
    const auto verified_lo = declare_parameter("verified_launch_minimum", std::vector<double>{});
    const auto verified_hi = declare_parameter("verified_launch_maximum", std::vector<double>{});
    [[maybe_unused]] const double verified_lifetime =
        declare_parameter("verified_launch_lifetime_s", 0.);
    ground_contact_reference_ = declare_parameter("ground_contact_clearance_m", 0.);
    ground_contact_tolerance_ = declare_parameter("ground_contact_tolerance_m", 0.);
    ground_contact_max_variance_ = declare_parameter("ground_contact_max_variance_m2", .01);
    if (!std::isfinite(ground_contact_reference_) || ground_contact_reference_ < 0 ||
        !std::isfinite(ground_contact_tolerance_) || ground_contact_tolerance_ < 0 ||
        !std::isfinite(ground_contact_max_variance_) || ground_contact_max_variance_ <= 0 ||
        (ground_contact_reference_ > 0 && (ground_contact_tolerance_ <= 0 ||
                                           ground_contact_tolerance_ >= ground_contact_reference_)))
      throw std::invalid_argument(
          "invalid commissioned ground-contact geometry/uncertainty bounds");
#ifdef ROBOTICS_PHYSICAL
    if (!forward_only_ || max_yaw_rate_ <= 0 || heading_tolerance_ <= 0 || stop_speed_ <= 0 ||
        max_jerk_ <= 0 || latency_ <= 0 || localization_margin_ <= 0 || takeoff_height_ <= 0 ||
        verified_lo.size() != 3 || verified_hi.size() != 3 || verified_lifetime <= 0 ||
        verified_lifetime > 30)
      throw std::invalid_argument(
          "measured forward, yaw, latency, uncertainty and launch clearance limits required");
#endif
    declare_parameter("map_minimum", std::vector<double>{-1, -2, 0});
    declare_parameter("map_maximum", std::vector<double>{7, 2, 3});
    auto lo = get_parameter("map_minimum").as_double_array();
    auto hi = get_parameter("map_maximum").as_double_array();
    if (lo.size() != 3 || hi.size() != 3 || get_parameter("vehicle_clearance_m").as_double() <= 0 ||
        get_parameter("braking_acceleration_mps2").as_double() <= 0)
      throw std::invalid_argument("invalid vehicle envelope or map bounds");
    map_ = nav::VoxelMap({lo[0], lo[1], lo[2]}, {hi[0], hi[1], hi[2]},
                         declare_parameter("map_resolution_m", .25), nav::Occupancy::kFree);
    body_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
        "flight/odometry", rclcpp::SensorDataQoS().keep_last(1),
        [this](nav_msgs::msg::Odometry::SharedPtr m) {
          const double stamp = rclcpp::Time(m->header.stamp).seconds();
          const auto& q = m->pose.pose.orientation;
          if (m->header.frame_id != "map" || m->child_frame_id != "base_link" ||
              stamp <= heading_stamp_ || stamp > now().seconds() || now().seconds() - stamp > .25 ||
              m->pose.covariance[35] <= 0)
            return;
          const double length = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
          if (!std::isfinite(length) || std::abs(length - 1) > 1e-4)
            return;
          std::lock_guard<std::mutex> lock(mu_);
          state_.yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          state_.yaw_rate = m->twist.twist.angular.z;
          heading_stamp_ = stamp;
        });
    clearance_pub_ = create_publisher<std_msgs::msg::String>("flight/clearance", 1);
    controller_active_sub_ = create_subscription<std_msgs::msg::Bool>(
        "flight/navigation_active", rclcpp::QoS(1).transient_local().reliable(),
        [this](std_msgs::msg::Bool::SharedPtr m) {
          controller_active_ = m->data;
          controller_active_time_ = now().seconds();
        });
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "mission/navigation_enabled", 1, [this](std_msgs::msg::Bool::SharedPtr m) {
          if (!m->data && navigation_enabled_) {
            trajectory_.reset();
            attempted_ = true;
            std::lock_guard<std::mutex> l(reference_mu_);
            reference_trajectory_.reset();
          }
          navigation_enabled_ = m->data;
        });
    intent_ = create_subscription<geometry_msgs::msg::Vector3>(
        "mission/direction", 1, [this](geometry_msgs::msg::Vector3::SharedPtr m) {
          const nav::Vec3 d{m->x, m->y, m->z};
          if (!navigation_enabled_ || landing_latched_ || !nav::finite(d) ||
              std::abs(nav::norm(d) - 1) > 0.01)
            return;
          std::lock_guard<std::mutex> l(mu_);
          if (!state_valid_ || now().seconds() - state_.stamp > .25)
            return;
          if (now().seconds() - last_intent_ < .5)
            return;
          if ((trajectory_ || aligning_ || preempting_) &&
              nav::dot(d, last_direction_) > std::cos(.2))
            return;
          goal_ = nav::add(state_.position, nav::mul(d, declare_lookahead_));
          if (forward_only_) {
            aligning_ = false;
            preempting_ = true;
          }
          last_direction_ = d;
          last_intent_ = now().seconds();
          trajectory_.reset();
          attempted_ = false;
        });
    declare_lookahead_ = declare_parameter("lookahead_m", 1.0);
    scenario_ = get_parameter("scenario").as_string();
    use_perception_map_ = get_parameter("use_perception_map").as_bool();
    goal_ = {get_parameter("goal_x").as_double(), get_parameter("goal_y").as_double(),
             get_parameter("goal_z").as_double()};
    attempted_ = !get_parameter("auto_start").as_bool();
    if (use_perception_map_) {
      if (!get_parameter("unknown_is_free").as_bool())
        map_.fill(nav::Occupancy::kUnknown);
    } else
      configure_map();
#ifdef ROBOTICS_PHYSICAL
    map_.seed_verified_free({verified_lo[0], verified_lo[1], verified_lo[2]},
                            {verified_hi[0], verified_hi[1], verified_hi[2]}, now().seconds(),
                            verified_lifetime);
    verified_contact_lo_ = {verified_lo[0], verified_lo[1], verified_lo[2]};
    verified_contact_hi_ = {verified_hi[0], verified_hi[1], verified_hi[2]};
    verified_contact_until_ = now().seconds() + verified_lifetime;
#endif
    occupancy_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("mapping/occupied_voxels",
                                                                     rclcpp::SensorDataQoS());
    command_ = create_publisher<flight_interfaces::msg::ControlCommand>(
        "control/acceleration", rclcpp::QoS(1).best_effort());
    trajectory_pub_ = create_publisher<flight_interfaces::msg::TimedTrajectory>(
        "planning/trajectory", rclcpp::QoS(1).transient_local().reliable());
    trajectory_sub_ = create_subscription<flight_interfaces::msg::TimedTrajectory>(
        "planning/trajectory", rclcpp::QoS(1).transient_local().reliable(),
        [this](flight_interfaces::msg::TimedTrajectory::SharedPtr m) { on_trajectory(*m); });
    status_ = create_publisher<std_msgs::msg::String>("mission/status", 10);
    land_request_ = create_subscription<std_msgs::msg::Empty>(
        "mission/land_request", 10,
        [this](std_msgs::msg::Empty::SharedPtr) { inhibit_navigation(); });
    navigation_stop_ = create_subscription<std_msgs::msg::Empty>(
        "mission/navigation_stop", 10,
        [this](std_msgs::msg::Empty::SharedPtr) { inhibit_navigation(); });
    navigation_inhibit_ = create_subscription<std_msgs::msg::Bool>(
        "mission/navigation_inhibited", rclcpp::QoS(1).transient_local().reliable(),
        [this](std_msgs::msg::Bool::SharedPtr m) {
          if (m->data)
            inhibit_navigation();
        });
    planner_status_ =
        create_publisher<flight_interfaces::msg::PlannerStatus>("planning/status", 10);
    estimate_ = create_subscription<flight_interfaces::msg::VehicleState>(
        get_parameter("state_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](flight_interfaces::msg::VehicleState::SharedPtr m) { on_state(*m); });
    if (use_perception_map_) {
      ground_sub_ = create_subscription<flight_interfaces::msg::GroundObservation>(
          "perception/ground", rclcpp::SensorDataQoS().keep_last(1),
          [this](flight_interfaces::msg::GroundObservation::SharedPtr m) {
            std::lock_guard<std::mutex> lock(mu_);
            ground_stamp_ = rclcpp::Time(m->header.stamp).seconds();
            ground_distance_ = m->vertical_distance_m;
            ground_valid_ =
                m->valid && m->attitude_valid && m->mounting_verified &&
                m->header.frame_id == "base_link" && std::isfinite(m->normal.x) &&
                std::isfinite(m->normal.y) && std::isfinite(m->normal.z) && m->normal.z >= .985 &&
                std::abs(m->normal.x * m->normal.x + m->normal.y * m->normal.y +
                         m->normal.z * m->normal.z - 1) < 1e-5 &&
                std::isfinite(m->variance_m2) && m->variance_m2 > 0 &&
                m->variance_m2 <= ground_contact_max_variance_ && std::isfinite(ground_distance_) &&
                ground_distance_ > 0 && m->samples >= 60 && std::isfinite(m->inlier_fraction) &&
                m->inlier_fraction >= .6;
          });
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
      cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          "perception/occupied_points", rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { on_cloud(*m); });
    }
    action_ = rclcpp_action::create_server<Navigate>(
        this, "navigate_to_pose",
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Navigate::Goal> g) {
          const auto& p = g->goal.pose.position;
          const bool accepted =
              !landing_latched_ && sensor_loss_at_ == 0 && !active_goal_ && !goal_reserved_ &&
              (g->goal.header.frame_id.empty() || g->goal.header.frame_id == "map") &&
              std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
          if (accepted)
            goal_reserved_ = true;
          return accepted ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                          : rclcpp_action::GoalResponse::REJECT;
        },
        [this](const std::shared_ptr<GoalHandle>) {
          cancel_requested_ = true;
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> h) {
          const auto& p = h->get_goal()->goal.pose.position;
          goal_ = {p.x, p.y, p.z};
          active_goal_ = h;
          goal_reserved_ = false;
          if (landing_latched_) {
            finish_action(false, "navigation cancelled by latched LAND request");
            return;
          }
          cancel_requested_ = false;
          trajectory_.reset();
          attempted_ = false;
        });
    timer_ = create_wall_timer(20ms, [this] { control(); });
  }

 private:
  bool ground_support_current(const nav::PlanningState& state, double t) {
    std::lock_guard<std::mutex> lock(mu_);
    return ground_contact_reference_ > 0 && ground_contact_tolerance_ > 0 && ground_valid_ &&
           ground_stamp_ <= t && t - ground_stamp_ <= .25 &&
           std::abs(state.stamp - ground_stamp_) <= .15 &&
           std::abs(state.position[2] - ground_distance_ + ground_contact_reference_) <=
               ground_contact_tolerance_;
  }
  void publish_clearance() {
    const double t = now().seconds();
    if (t - last_clearance_calculation_ < .1) {
      if (!cached_clearance_.empty()) {
        std_msgs::msg::String m;
        m.data = cached_clearance_;
        clearance_pub_->publish(m);
      }
      return;
    }
    last_clearance_calculation_ = t;
    bool takeoff = false, landing = false, rotation = false;
    nav::PlanningState s;
    {
      std::lock_guard<std::mutex> lock(mu_);
      s = state_;
    }
    const bool support_current = ground_support_current(s, t);
    if (state_valid_ && t - s.stamp <= .15 && map_updates_ >= 3 &&
        t - last_map_stamp_ <= get_parameter("map_observation_lifetime_s").as_double()) {
      std::lock_guard<std::mutex> lock(map_mu_);
      if (support_current) {
        const double radius = get_parameter("vehicle_clearance_m").as_double() +
                              localization_margin_ + get_parameter("max_velocity").as_double() * .1;
        auto top = s.position, floor = s.position;
        top[2] = takeoff_height_;
        floor[2] = 0;
        rotation = map_.ground_contact_corridor_clear(
            s.position, s.position, radius, -ground_contact_reference_, ground_contact_tolerance_);
        takeoff = rotation && map_.ground_contact_corridor_clear(s.position, top, radius,
                                                                 -ground_contact_reference_,
                                                                 ground_contact_tolerance_);
        landing = rotation && map_.ground_contact_corridor_clear(s.position, floor, radius,
                                                                 -ground_contact_reference_,
                                                                 ground_contact_tolerance_);
      } else {
        auto envelope =
            map_.inflated(get_parameter("vehicle_clearance_m").as_double() + localization_margin_ +
                              get_parameter("max_velocity").as_double() * .1,
                          true);
        rotation = !envelope.occupied(s.position);
        auto top = s.position;
        top[2] = takeoff_height_;
        auto floor = s.position;
        floor[2] = 0;
        takeoff =
            rotation && !envelope.segment_occupied(s.position, top, map_.resolution() * .2, true);
        landing =
            rotation && !envelope.segment_occupied(s.position, floor, map_.resolution() * .2, true);
      }
    }
    std_msgs::msg::String m;
    m.data = nlohmann::json{{"stamp", t},
                            {"takeoff", takeoff},
                            {"landing", landing},
                            {"rotation", rotation},
                            {"ground_contact_surface_current", support_current},
                            {"ground_contact_volume_seeded", ground_seeded_}}
                 .dump();
    cached_clearance_ = m.data;
    clearance_pub_->publish(m);
  }
  void inhibit_navigation() {
    // Permanent for this process lifetime. No reset command can override LAND.
    // No descent, throttle or physical command is synthesized here.
    landing_latched_ = true;
    attempted_ = true;
    trajectory_.reset();
    {
      std::lock_guard<std::mutex> lock(reference_mu_);
      reference_trajectory_.reset();
    }
    finish_action(false, "navigation cancelled by latched LAND request");
    publish_status("land_requested:navigation inhibited; controller landing confirmation required");
  }
  double clearance() const {
    return get_parameter("vehicle_clearance_m").as_double() + localization_margin_ +
           get_parameter("max_velocity").as_double() * latency_ +
           std::pow(get_parameter("max_velocity").as_double(), 2) /
               (2 * get_parameter("braking_acceleration_mps2").as_double());
  }
  void configure_map() {
    if (scenario_ == "static") {
      map_.fill_box({1.5, -.6, 0}, {2.5, .6, 2.5});
      map_.fill_box({3.2, -2, 0}, {3.8, -.4, 2.5});
    } else if (scenario_ == "constrained") {
      map_.fill_box({1, -2, 0}, {1.7, .3, 2.4});
      map_.fill_box({2.4, -.3, 0}, {3.1, 2, 2.4});
    } else if (scenario_ == "failure")
      map_.fill_box({1, -2, 0}, {4.5, 2, 3});
  }
  void on_state(const flight_interfaces::msg::VehicleState& m) {
    std::lock_guard<std::mutex> l(mu_);
    auto position = point(m.position), velocity = vec(m.velocity);
    double stamp = rclcpp::Time(m.header.stamp).seconds();
    if (m.header.frame_id != "map" || m.ground_truth || !nav::finite(position) ||
        !nav::finite(velocity) || stamp <= state_.stamp || stamp > now().seconds() + .01) {
      state_valid_ = false;
      return;
    }
    state_ = {position, velocity, stamp, state_.yaw, state_.yaw_rate};
    state_valid_ = m.valid;
  }
  void on_cloud(const sensor_msgs::msg::PointCloud2& m) {
    double stamp = rclcpp::Time(m.header.stamp).seconds();
    if (m.header.frame_id != "map" || stamp <= last_map_stamp_ || stamp > now().seconds() ||
        now().seconds() - stamp > .5)
      return;
    nav::PlanningState map_state;
    {
      std::lock_guard<std::mutex> l(mu_);
      if (!state_valid_ || now().seconds() - state_.stamp > .5)
        return;
      map_state = state_;
    }
    nav::Vec3 sensor_origin;
    try {
      const auto transform = tf_buffer_->lookupTransform("map", "left_camera_rectified_frame",
                                                         rclcpp::Time(m.header.stamp),
                                                         rclcpp::Duration::from_seconds(.1));
      sensor_origin = vec(transform.transform.translation);
    } catch (const tf2::TransformException&) {
      return;  // No ray clearing without a timestamp-aligned sensor origin.
    }
    const bool support_current = ground_support_current(map_state, now().seconds());
    std::lock_guard<std::mutex> map_lock(map_mu_);
    const auto begin = std::chrono::steady_clock::now();
    try {
      std::vector<nav::Vec3> points;
      std::vector<std::uint8_t> ground_labels;
      std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> support;
      for (const auto& field : m.fields)
        if (field.name == "ground" && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
            field.count == 1)
          support = std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(m, "ground");
      sensor_msgs::PointCloud2ConstIterator<float> x(m, "x"), y(m, "y"), z(m, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        nav::Vec3 p{*x, *y, *z};
        if (nav::finite(p)) {
          points.push_back(p);
          ground_labels.push_back(support && support_current && **support == 1.f &&
                                  std::abs(p[2] + ground_contact_reference_) <=
                                      ground_contact_tolerance_ + .025);
        }
        if (support)
          ++(*support);
      }
      if (points.empty())
        return;
#ifdef ROBOTICS_PHYSICAL
      // Expire old free-space evidence, including regions now outside the stereo FOV.
      map_.expire_observations(rclcpp::Time(m.header.stamp).seconds(),
                               get_parameter("map_observation_lifetime_s").as_double());
#endif
      map_.integrate_cloud(sensor_origin, points, 8, rclcpp::Time(m.header.stamp).seconds(),
                           ground_labels);
      const double observation_time = rclcpp::Time(m.header.stamp).seconds();
      const double remaining = verified_contact_until_ - observation_time;
      if (!ground_seeded_ && support_current && remaining > 0 &&
          verified_contact_lo_[2] <= -ground_contact_reference_ &&
          verified_contact_hi_[2] >= -ground_contact_reference_) {
        map_.seed_support_plane(verified_contact_lo_, verified_contact_hi_,
                                -ground_contact_reference_, observation_time,
                                std::min(30., remaining));
        ground_seeded_ = true;
      }
      ++map_updates_;
      map_changed_ = true;
      last_map_stamp_ = rclcpp::Time(m.header.stamp).seconds();
      last_map_ms_ =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
              .count();
      sensor_msgs::msg::PointCloud2 occupied;
      occupied.header = m.header;
      sensor_msgs::PointCloud2Modifier mod(occupied);
      mod.setPointCloud2FieldsByString(1, "xyz");
      auto centers = map_.occupied_centers();
      mod.resize(centers.size());
      sensor_msgs::PointCloud2Iterator<float> ox(occupied, "x"), oy(occupied, "y"),
          oz(occupied, "z");
      for (const auto& p : centers) {
        *ox = p[0];
        *oy = p[1];
        *oz = p[2];
        ++ox;
        ++oy;
        ++oz;
      }
      occupancy_pub_->publish(occupied);
    } catch (const std::runtime_error&) {
      map_corrupt_ = true;
    }
  }
  void publish_status(const std::string& s) {
    if (s != last_status_) {
      RCLCPP_INFO(get_logger(), "mission_status=%s", s.c_str());
      last_status_ = s;
    }
    std_msgs::msg::String m;
    m.data = s;
    status_->publish(m);
  }
  bool plan(const nav::PlanningState& start) {
    publish_status("planning");
    flight_interfaces::msg::PlannerStatus ps;
    ps.stamp = now();
    ps.state = ps.PLANNING;
    planner_status_->publish(ps);
    const auto pipeline_begin = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> map_lock(map_mu_);
    // Simulation reserves extra room for later observations above its 0.25 m envelope.
    // Physical mode always includes the configured vehicle clearance and braking reserve.
    const bool physical = get_parameter("system_mode").as_string() == "physical";
    nav::VoxelMap collision_map =
        use_perception_map_ ? map_.inflated(physical ? clearance() : .5, physical) : map_;
    RCLCPP_INFO(get_logger(),
                "planning state=(%.3f,%.3f,%.3f) velocity=(%.3f,%.3f,%.3f) occupied=%zu",
                start.position[0], start.position[1], start.position[2], start.velocity[0],
                start.velocity[1], start.velocity[2], collision_map.occupied_centers().size());
    nav::KinodynamicConfig cfg;
    cfg.heuristic_weight = 2;
    cfg.primitive_duration = get_parameter("primitive_duration").as_double();
    cfg.velocity_resolution = get_parameter("velocity_resolution").as_double();
    cfg.max_velocity = get_parameter("max_velocity").as_double();
    cfg.max_acceleration = get_parameter("max_acceleration").as_double();
    cfg.timeout_s = get_parameter("planning_timeout").as_double();
    cfg.goal_position_tolerance = get_parameter("goal_position_tolerance").as_double();
    cfg.goal_velocity_tolerance = get_parameter("goal_velocity_tolerance").as_double();
    cfg.forward_only = forward_only_;
    cfg.max_yaw_rate = max_yaw_rate_;
    cfg.heading_tolerance = heading_tolerance_;
    cfg.stop_speed = stop_speed_;
    if (active_goal_ && active_goal_->get_goal()->position_tolerance > 0)
      cfg.goal_position_tolerance = std::min(cfg.goal_position_tolerance,
                                             double(active_goal_->get_goal()->position_tolerance));
    auto global = nav::KinodynamicAStar(cfg).plan(start, goal_, collision_map);
    last_planning_ms_ = global.planning_time_s * 1000;
    ps.planning_latency_ms = last_planning_ms_;
    ps.explored_states = global.expanded;
    if (!global.success) {
      ps.state = ps.FAILED;
      ps.detail = global.message;
      planner_status_->publish(ps);
      publish_status("failed:" + global.message);
      finish_action(false, global.message);
      return false;
    }
    std::vector<nav::Vec3> guide;
    leg_partial_ = false;
    if (forward_only_ && global.states.size() > 1 &&
        std::abs(std::remainder(global.states[1].yaw - start.yaw, 2 * 3.141592653589793)) >
            heading_tolerance_) {
      aligning_ = true;
      alignment_yaw_ = global.states[1].yaw;
      for (std::size_t i = 2;
           i < global.states.size() && nav::norm(global.states[i].velocity) <= stop_speed_; ++i)
        alignment_yaw_ = global.states[i].yaw;
      publish_status(
          "aligning:translation inhibited until measured heading and residual motion settle");
      return true;
    }
    for (const auto& s : global.states) {
      if (forward_only_ &&
          std::abs(std::remainder(s.yaw - start.yaw, 2 * 3.141592653589793)) > heading_tolerance_) {
        leg_partial_ = true;
        break;
      }
      guide.push_back(s.position);
    }
    if (!leg_partial_ && nav::norm(nav::sub(guide.back(), goal_)) > .01)
      guide.push_back(goal_);
    if (guide.size() < 2) {
      publish_status("failed:no executable forward segment");
      return false;
    }
    if (forward_only_) {
      const nav::Vec3 axis{std::cos(start.yaw), std::sin(start.yaw), 0};
      double free_distance = 0;
      for (double d = map_.resolution() * .2; d <= 8; d += map_.resolution() * .2) {
        if (collision_map.occupied(nav::add(start.position, nav::mul(axis, d))))
          break;
        free_distance = d;
      }
      cfg.max_velocity = std::min(
          cfg.max_velocity,
          nav::observable_speed_limit(free_distance, localization_margin_, latency_,
                                      get_parameter("braking_acceleration_mps2").as_double()));
      if (cfg.max_velocity <= stop_speed_ || nav::norm(start.velocity) > cfg.max_velocity) {
        publish_status("failed:insufficient observable stopping distance");
        return false;
      }
    }
    while (guide.size() < 4)
      guide.insert(guide.end() - 1, nav::mul(nav::add(guide[guide.size() - 2], guide.back()), .5));
    const nav::DynamicLimits limits{cfg.max_velocity, cfg.max_acceleration};
    nav::EgoConfig optimization;
    optimization.endpoint_velocity_constraints = true;
    if (forward_only_)
      optimization.timeout_s = get_parameter("planning_timeout").as_double();
    auto local = nav::EgoOptimizer(optimization)
                     .optimize(guide, collision_map, std::max(5., global.cost * 1.8), limits,
                               start.velocity);
    last_optimization_ms_ = local.optimization_time_s * 1000;
    if (!local.success && use_perception_map_) {
      // The unconstrained smoothness cost can cut a global route's corners.
      // Retry with stronger route adherence, always validating the actual curve.
      for (double guidance_weight : {20.0, 200.0}) {
        nav::EgoConfig recovery;
        recovery.guidance_weight = guidance_weight;
        recovery.collision_weight = 1000.0;
        recovery.endpoint_velocity_constraints = true;
        recovery.timeout_s = optimization.timeout_s;
        auto candidate = nav::EgoOptimizer(recovery).optimize(
            guide, collision_map, std::max(5., global.cost * 1.8), limits, start.velocity);
        last_optimization_ms_ += candidate.optimization_time_s * 1000;
        local = std::move(candidate);
        if (local.success)
          break;
      }
    }
    if (local.success && forward_only_ &&
        !nav::forward_curve(*local.trajectory, start.yaw, heading_tolerance_, max_jerk_)) {
      local.success = false;
      local.message = "forward/yaw/jerk curve feasibility rejected";
    }
    if (!local.success) {
      ps.state = ps.FAILED;
      ps.detail = local.message;
      planner_status_->publish(ps);
      publish_status("failed:" + local.message);
      finish_action(false, local.message);
      return false;
    }
    trajectory_ = local.trajectory;
    trajectory_yaw_ = start.yaw;
    leg_goal_ = guide.back();
    trajectory_start_ = now();
    ++trajectory_id_;
    publish_trajectory();
    last_pipeline_ms_ =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pipeline_begin)
            .count();
    ps.state = ps.TRACKING;
    ps.detail = "native global and local trajectory accepted";
    planner_status_->publish(ps);
    publish_status(replans_ ? "tracking:replanned" : "tracking");
    return true;
  }
  void publish_trajectory() {
    flight_interfaces::msg::TimedTrajectory msg;
    msg.header.stamp = trajectory_start_;
    msg.header.frame_id = "map";
    msg.trajectory_id = trajectory_id_;
    msg.duration = trajectory_->duration();
    for (auto& s : trajectory_->sample(.02)) {
      flight_interfaces::msg::TrajectoryPoint p;
      p.time_from_start = rclcpp::Duration::from_seconds(s.time);
      set(p.position, s.position);
      set(p.velocity, s.velocity);
      set(p.acceleration, s.acceleration);
      p.heading = trajectory_yaw_;
      p.heading_rate = 0;
      p.translation_enabled = true;
      msg.points.push_back(p);
    }
    trajectory_pub_->publish(msg);
  }
  void on_trajectory(const flight_interfaces::msg::TimedTrajectory& m) {
    if (m.header.frame_id != "map" || m.points.size() < 2 || !std::isfinite(m.duration) ||
        m.duration <= 0)
      return;
    double previous = -1.0;
    for (const auto& p : m.points) {
      const double t = rclcpp::Duration(p.time_from_start).seconds();
      if (!std::isfinite(t) || t <= previous || !nav::finite(point(p.position)) ||
          !nav::finite(vec(p.velocity)) || !nav::finite(vec(p.acceleration)))
        return;
      previous = t;
    }
    if (std::abs(rclcpp::Duration(m.points.front().time_from_start).seconds()) > 1e-6 ||
        std::abs(previous - m.duration) > 1e-3)
      return;
    std::lock_guard<std::mutex> lock(reference_mu_);
    if (m.trajectory_id == trajectory_id_)
      reference_trajectory_ = std::make_shared<flight_interfaces::msg::TimedTrajectory>(m);
  }
  static robotics::control::Reference sample_reference(
      const flight_interfaces::msg::TimedTrajectory& m, double t) {
    const auto stamp = rclcpp::Time(m.header.stamp).seconds() + t;
    auto it =
        std::lower_bound(m.points.begin(), m.points.end(), t, [](const auto& p, double value) {
          return rclcpp::Duration(p.time_from_start).seconds() < value;
        });
    if (it == m.points.begin() || it == m.points.end()) {
      const auto& p = it == m.points.end() ? m.points.back() : *it;
      return {point(p.position), vec(p.velocity), vec(p.acceleration), stamp};
    }
    const auto& a = *(it - 1);
    const auto& b = *it;
    const double ta = rclcpp::Duration(a.time_from_start).seconds();
    const double tb = rclcpp::Duration(b.time_from_start).seconds();
    const double alpha = (t - ta) / (tb - ta);
    auto blend = [alpha](const nav::Vec3& x, const nav::Vec3& y) {
      return nav::add(nav::mul(x, 1 - alpha), nav::mul(y, alpha));
    };
    return {blend(point(a.position), point(b.position)), blend(vec(a.velocity), vec(b.velocity)),
            blend(vec(a.acceleration), vec(b.acceleration)), stamp};
  }
  void control() {
    if (forward_only_)
      publish_clearance();
    if (landing_latched_)
      return;
    if (sensor_loss_at_ > 0) {
      // Keep the simulator running long enough to complete and observe its bounded stop.
      // This latch prevents old references or a new goal from resuming motion.
      brake();
      if (now().seconds() - sensor_loss_at_ >= 2.0)
        rclcpp::shutdown();
      return;
    }
#ifdef ROBOTICS_PHYSICAL
    if (!navigation_enabled_ || !controller_active_ ||
        now().seconds() - controller_active_time_ > .25) {
      if (trajectory_) {
        trajectory_.reset();
        attempted_ = true;
      }
      return;
    }
#endif
    nav::PlanningState s;
    bool valid;
    {
      std::lock_guard<std::mutex> l(mu_);
      s = state_;
      valid = state_valid_;
    }
#ifdef ROBOTICS_PHYSICAL
    if (valid && nav::norm(s.velocity) > get_parameter("max_velocity").as_double() + 1e-6) {
      publish_status("failed:measured velocity exceeds commissioned limit");
      brake();
      trajectory_.reset();
      attempted_ = true;
      finish_action(false, "measured velocity exceeds commissioned limit");
      return;
    }
#endif
    if (cancel_requested_ && active_goal_) {
      brake();
      publish_status("cancelled:operator request");
      auto result = std::make_shared<Navigate::Result>();
      result->success = false;
      result->detail = "operator cancellation";
      active_goal_->canceled(result);
      active_goal_.reset();
      trajectory_.reset();
      cancel_requested_ = false;
      attempted_ = true;
      return;
    }
    if (map_corrupt_) {
      publish_status("failed:map corruption");
      brake();
      finish_action(false, "map corruption");
      rclcpp::shutdown();
      return;
    }
    if (use_perception_map_ &&
        map_updates_ < std::size_t(get_parameter("minimum_map_updates").as_int())) {
      if (active_goal_ && last_map_stamp_ > 0 &&
          now().seconds() - last_map_stamp_ >
              get_parameter("map_observation_lifetime_s").as_double()) {
        brake();
        publish_status("failed:perception map unavailable");
        finish_action(false, "perception map unavailable");
        rclcpp::shutdown();
        return;
      }
      publish_status("waiting:perception map");
      return;
    }
    if (get_parameter("system_mode").as_string() == "simulation" && trajectory_ &&
        now().seconds() - trajectory_start_.seconds() < .5 &&
        (s.stamp < trajectory_start_.seconds() ||
         (use_perception_map_ && last_map_stamp_ < trajectory_start_.seconds()))) {
      // Planning blocks this callback group. Hold while queued post-plan observations
      // arrive, with the same bounded freshness deadline and no tracking commands.
      brake();
      return;
    }
    if (!valid || now().seconds() - s.stamp > .5 ||
        (use_perception_map_ && last_map_stamp_ > 0 &&
         now().seconds() - last_map_stamp_ >
             get_parameter("map_observation_lifetime_s").as_double())) {
      if (trajectory_ || active_goal_) {
        flight_interfaces::msg::PlannerStatus ps;
        ps.stamp = now();
        ps.state = ps.FAILED;
        ps.detail = "localization or map unavailable";
        trajectory_.reset();
        attempted_ = true;
        {
          std::lock_guard<std::mutex> lock(reference_mu_);
          reference_trajectory_.reset();
        }
        brake();
        publish_status("failed:localization or map unavailable");
        planner_status_->publish(ps);
        finish_action(false, "localization or map unavailable");
        if (get_parameter("system_mode").as_string() == "simulation")
          sensor_loss_at_ = now().seconds();
        else
          rclcpp::shutdown();
      } else
        publish_status("waiting:localization");
      return;
    }
    if (forward_only_) {
      if (now().seconds() - heading_stamp_ > .15) {
        brake();
        publish_status("failed:heading feedback stale");
        return;
      }
      if (preempting_) {
        brake();
        if (nav::norm(s.velocity) > stop_speed_)
          return;
        preempting_ = false;
        attempted_ = false;
      }
      if (aligning_) {
        flight_interfaces::msg::ControlCommand hold;
        hold.header.stamp = now();
        hold.header.frame_id = "map";
        hold.trajectory_id = trajectory_id_;
        hold.braking = true;
        hold.heading = alignment_yaw_;
        hold.heading_valid = true;
        command_->publish(hold);
        if (std::abs(std::remainder(s.yaw - alignment_yaw_, 2 * 3.141592653589793)) <=
                heading_tolerance_ &&
            std::abs(s.yaw_rate) <= max_yaw_rate_ * .1 && nav::norm(s.velocity) <= stop_speed_) {
          aligning_ = false;
          attempted_ = false;
        }
        return;
      }
      if (trajectory_ && std::abs(std::remainder(s.yaw - trajectory_yaw_, 2 * 3.141592653589793)) >
                             heading_tolerance_) {
        brake();
        trajectory_.reset();
        aligning_ = true;
        alignment_yaw_ = trajectory_yaw_;
        return;
      }
    }
    if (!trajectory_) {
      if (!attempted_) {
        attempted_ = true;
        if (!plan(s) && !active_goal_ && get_parameter("system_mode").as_string() == "simulation")
          rclcpp::shutdown();
      }
      return;
    }
    double elapsed = (now() - trajectory_start_).seconds();
    if (forward_only_ && leg_partial_ && elapsed >= trajectory_->duration() &&
        nav::norm(nav::sub(s.position, leg_goal_)) <
            get_parameter("goal_position_tolerance").as_double() &&
        nav::norm(s.velocity) <= stop_speed_) {
      brake();
      trajectory_.reset();
      attempted_ = false;
      return;
    }
    if (use_perception_map_ && map_changed_) {
      map_changed_ = false;
      if (active_unsafe(elapsed)) {
        brake();
        replan_event_begin_ = std::chrono::steady_clock::now();
        awaiting_replan_control_ = true;
        trajectory_.reset();
        ++replans_;
        if (!plan(s)) {
          brake();
          rclcpp::shutdown();
          return;
        }
        // Planning can block the single-threaded executor long enough for this
        // state sample to expire. Process queued observations before tracking.
        return;
      }
    }
    if (scenario_ == "dynamic" && !dynamic_added_ && elapsed > 2) {
      dynamic_added_ = true;
      replan_event_begin_ = std::chrono::steady_clock::now();
      awaiting_replan_control_ = true;
      map_.fill_box({2.3, -.45, 0}, {3.0, .45, 2.5});
      if (active_unsafe(elapsed)) {
        brake();
        trajectory_.reset();
        ++replans_;
        if (!plan(s)) {
          brake();
          if (!active_goal_)
            rclcpp::shutdown();
          return;
        }
        return;
      } else
        awaiting_replan_control_ = false;
    }
    if (!trajectory_)
      return;
    if (elapsed >
        trajectory_->duration() + get_parameter("trajectory_expiration_grace").as_double()) {
      brake();
      publish_status("failed:trajectory expired before goal reached");
      finish_action(false, "trajectory expired before goal reached");
      trajectory_.reset();
      attempted_ = true;
      return;
    }
    const auto callback_begin = std::chrono::steady_clock::now();
    if (last_control_ != std::chrono::steady_clock::time_point{})
      control_intervals_ms_.add(
          std::chrono::duration<double, std::milli>(callback_begin - last_control_).count());
    last_control_ = callback_begin;
    double t = std::clamp(elapsed, 0., trajectory_->duration());
    std::shared_ptr<flight_interfaces::msg::TimedTrajectory> received;
    {
      std::lock_guard<std::mutex> lock(reference_mu_);
      received = reference_trajectory_;
    }
    if (!received || received->trajectory_id != trajectory_id_ ||
        rclcpp::Time(received->header.stamp) != trajectory_start_) {
      brake();
      return;
    }
    auto ref = sample_reference(*received, t);
    if (t >= received->duration) {
      ref.velocity = {};
      ref.acceleration = {};
    }
    if (nav::norm(nav::sub(s.position, ref.position)) >
        get_parameter("replan_position_error").as_double()) {
      brake();
      trajectory_.reset();
      ++replans_;
      if (!plan(s) && !active_goal_ && get_parameter("system_mode").as_string() == "simulation")
        rclcpp::shutdown();
      return;
    }
    robotics::control::State st{s.position, s.velocity, s.stamp, valid};
    const double control_now = now().seconds();
    auto c = tracker_.update(control_now, ref, st);
    if (!c) {
      RCLCPP_ERROR(get_logger(), "tracker rejected state: reason=%s age_s=%.6f state_valid=%d",
                   tracker_.failure_reason().c_str(), control_now - st.stamp, valid);
      publish_status("failed:" + tracker_.failure_reason());
      finish_action(false, tracker_.failure_reason());
      brake();
      if (!active_goal_ && get_parameter("system_mode").as_string() == "simulation")
        rclcpp::shutdown();
      return;
    }
    tracking_error_squared_ += c->tracking_error * c->tracking_error;
    max_tracking_error_ = std::max(max_tracking_error_, c->tracking_error);
    ++tracking_samples_;
    flight_interfaces::msg::ControlCommand msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.trajectory_id = trajectory_id_;
    msg.heading = trajectory_yaw_;
    msg.heading_valid = forward_only_;
    set(msg.acceleration, c->acceleration);
    command_->publish(msg);
    if (awaiting_replan_control_) {
      RCLCPP_INFO(get_logger(), "perception_replan image_to_control_ms=%.6f map_update_ms=%.6f",
                  (now().seconds() - last_map_stamp_) * 1000, last_map_ms_);
      integrated_replan_ms_ = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - replan_event_begin_)
                                  .count();
      awaiting_replan_control_ = false;
    }
    callback_times_ms_.add(
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - callback_begin)
            .count());
    if (active_goal_) {
      auto feedback = std::make_shared<Navigate::Feedback>();
      feedback->current_pose.header.stamp = now();
      feedback->current_pose.header.frame_id = "map";
      set(feedback->current_pose.pose.position, s.position);
      feedback->distance_remaining = nav::norm(nav::sub(s.position, goal_));
      feedback->planner_state = flight_interfaces::msg::PlannerStatus::TRACKING;
      active_goal_->publish_feedback(feedback);
    }
    const double goal_tolerance = active_goal_ && active_goal_->get_goal()->position_tolerance > 0
                                      ? double(active_goal_->get_goal()->position_tolerance)
                                      : .15;
    if (elapsed >= trajectory_->duration() &&
        nav::norm(nav::sub(s.position, goal_)) < goal_tolerance && nav::norm(s.velocity) < .15) {
      publish_status("succeeded");
      report_metrics(s);
      finish_action(true, "goal reached");
      trajectory_.reset();
      attempted_ = true;
      if (!active_goal_ && get_parameter("system_mode").as_string() == "simulation")
        rclcpp::shutdown();
    }
  }
  void finish_action(bool success, const std::string& detail) {
    if (!active_goal_)
      return;
    auto handle = active_goal_;
    active_goal_.reset();
    if (!rclcpp::ok())
      return;
    auto result = std::make_shared<Navigate::Result>();
    result->success = success;
    result->detail = detail;
    try {
      if (success)
        handle->succeed(result);
      else
        handle->abort(result);
    } catch (const std::exception& error) {
      RCLCPP_WARN(get_logger(), "navigation result unavailable: %s", error.what());
    }
  }
  void report_metrics(const nav::PlanningState& s) {
    RCLCPP_INFO(
        get_logger(),
        "metrics planning_ms=%.6f optimization_ms=%.6f pipeline_ms=%.6f integrated_replan_ms=%.6f "
        "replans=%zu rms_error_m=%.6f max_error_m=%.6f final_error_m=%.6f control_mean_ms=%.6f "
        "control_max_ms=%.6f deadline_misses=%zu callback_mean_ms=%.6f callback_max_ms=%.6f",
        last_planning_ms_, last_optimization_ms_, last_pipeline_ms_, integrated_replan_ms_,
        replans_, std::sqrt(tracking_error_squared_ / std::max<std::size_t>(1, tracking_samples_)),
        max_tracking_error_, nav::norm(nav::sub(s.position, goal_)), control_intervals_ms_.mean(),
        control_intervals_ms_.maximum, control_intervals_ms_.misses, callback_times_ms_.mean(),
        callback_times_ms_.maximum);
  }
  builtin_interfaces::msg::Time state_stamp() {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(state_.stamp);
    t.nanosec = static_cast<uint32_t>((state_.stamp - t.sec) * 1e9);
    return t;
  }
  bool active_unsafe(double elapsed) {
    std::lock_guard<std::mutex> map_lock(map_mu_);
    const bool physical = get_parameter("system_mode").as_string() == "physical";
    auto collision_map =
        use_perception_map_ ? map_.inflated(physical ? clearance() : .25, physical) : map_;
    for (double t = std::max(0., elapsed); t <= trajectory_->duration(); t += .03)
      if (collision_map.occupied(trajectory_->position(t)))
        return true;
    return false;
  }
  void brake() {
    flight_interfaces::msg::ControlCommand m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    m.trajectory_id = trajectory_id_;
    m.braking = true;
    m.heading = state_.yaw;
    m.heading_valid = forward_only_ && now().seconds() - heading_stamp_ < .15;
    nav::Vec3 a{};
    {
      std::lock_guard<std::mutex> l(mu_);
      double n = nav::norm(state_.velocity);
      if (n > 1e-6)
        a = nav::mul(state_.velocity, -std::min(2.0, n / .02) / n);
    }
    set(m.acceleration, a);
    command_->publish(m);
  }
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr intent_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  bool navigation_enabled_{}, controller_active_{};
  double controller_active_time_{};
  double sensor_loss_at_{};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr controller_active_sub_;
  nav::Vec3 last_direction_{};
  double last_intent_{}, declare_lookahead_{1};
  nav::VoxelMap map_;
  nav::Vec3 goal_;
  std::string scenario_, last_status_;
  robotics::control::TrajectoryTracker tracker_;
  std::shared_ptr<nav::BSpline> trajectory_;
  nav::PlanningState state_{};
  bool state_valid_{}, attempted_{}, dynamic_added_{}, awaiting_replan_control_{},
      cancel_requested_{}, use_perception_map_{}, map_changed_{}, map_corrupt_{};
  bool goal_reserved_{};
  bool landing_latched_{};
  std::size_t replans_{}, tracking_samples_{}, map_updates_{};
  std::uint64_t trajectory_id_{};
  double last_map_stamp_{}, last_map_ms_{}, last_planning_ms_{}, last_optimization_ms_{},
      last_pipeline_ms_{}, integrated_replan_ms_{}, tracking_error_squared_{},
      max_tracking_error_{};
  RunningMetric control_intervals_ms_, callback_times_ms_;
  std::chrono::steady_clock::time_point last_control_{}, replan_event_begin_{};
  std::mutex mu_, map_mu_;
  std::mutex reference_mu_;
  std::shared_ptr<flight_interfaces::msg::TimedTrajectory> reference_trajectory_;
  rclcpp::Time trajectory_start_{0, 0, RCL_ROS_TIME};
  rclcpp_action::Server<Navigate>::SharedPtr action_;
  std::shared_ptr<GoalHandle> active_goal_;
  rclcpp::Publisher<flight_interfaces::msg::ControlCommand>::SharedPtr command_;
  rclcpp::Publisher<flight_interfaces::msg::TimedTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Subscription<flight_interfaces::msg::TimedTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<flight_interfaces::msg::PlannerStatus>::SharedPtr planner_status_;
  rclcpp::Subscription<flight_interfaces::msg::VehicleState>::SharedPtr estimate_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr land_request_, navigation_stop_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_inhibit_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr occupancy_pub_;
  bool forward_only_{}, aligning_{}, preempting_{}, leg_partial_{};
  double max_yaw_rate_{}, heading_tolerance_{}, stop_speed_{}, max_jerk_{}, latency_{},
      localization_margin_{};
  double takeoff_height_{}, heading_stamp_{}, alignment_yaw_{}, trajectory_yaw_{};
  nav::Vec3 leg_goal_{};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr body_odometry_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr clearance_pub_;
  double last_clearance_calculation_{};
  std::string cached_clearance_;
  double ground_contact_reference_{}, ground_contact_tolerance_{}, ground_contact_max_variance_{};
  double ground_stamp_{}, ground_distance_{}, verified_contact_until_{};
  nav::Vec3 verified_contact_lo_{}, verified_contact_hi_{};
  bool ground_valid_{}, ground_seeded_{};
  rclcpp::Subscription<flight_interfaces::msg::GroundObservation>::SharedPtr ground_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto exec = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto autonomy = std::make_shared<AutonomyNode>();
#ifndef ROBOTICS_PHYSICAL
  std::shared_ptr<SimulatorNode> simulator;
  if (autonomy->get_parameter("simulate_vehicle").as_bool()) {
    simulator = std::make_shared<SimulatorNode>();
    exec->add_node(simulator);
  }
#endif
  exec->add_node(autonomy);
  exec->spin();
  rclcpp::shutdown();
}
