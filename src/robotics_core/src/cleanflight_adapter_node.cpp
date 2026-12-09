#include <sys/stat.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <string>

#include "flight_interfaces/msg/control_command.hpp"
#include "flight_interfaces/msg/ground_observation.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robotics_core/cleanflight_control.hpp"
#include "robotics_core/command_gate.hpp"
#include "robotics_core/msp_serial.hpp"
#include "robotics_core/operator_session.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
namespace flight = robotics::flight;
namespace msp = robotics::msp;
namespace nav = robotics::navigation;

class CleanflightAdapter final : public rclcpp::Node {
 public:
  CleanflightAdapter() : Node("cleanflight_adapter") {
    const auto operating_mode = declare_parameter("operating_mode", std::string("autonomous"));
    if (operating_mode != "autonomous" && operating_mode != "manual_stabilized")
      throw std::invalid_argument("select autonomous or manual_stabilized");
    manual_ = operating_mode == "manual_stabilized";
    const auto profile_path = declare_parameter("commissioning_file", std::string{});
    const auto device = declare_parameter("serial_device", std::string{});
    const int baud = declare_parameter("baud_rate", 115200);
    output_enabled_ = declare_parameter("hardware_output_enabled", false);
    verification_ = declare_parameter("propeller_free_verification", false);
    if (verification_ && !manual_)
      throw std::invalid_argument("propeller-free verification is limited to manual_stabilized");
    simulation_ = declare_parameter("simulation_mode", false);
    ground_source_ = declare_parameter("ground_source", "range");
    ground_max_variance_ = declare_parameter("ground_max_variance_m2", .01);
    if (!manual_ && ((ground_source_ != "range" && ground_source_ != "stereo") ||
                     !std::isfinite(ground_max_variance_) || ground_max_variance_ <= 0))
      throw std::invalid_argument(
          "select a supported ground source and positive uncertainty limit");
    std::ifstream file(profile_path);
    if (!file)
      throw std::invalid_argument("measured Cleanflight commissioning file required");
    flight::Json data;
    file >> data;
    profile_ = flight::CleanflightProfile::load(data, manual_, manual_);
    if (verification_ && (profile_.verification_throttle_limit < profile_.control.idle_throttle ||
                          profile_.verification_throttle_limit > 1200))
      throw std::invalid_argument(
          "propeller-free verification requires configured FC motor idle between receiver idle and "
          "1200 us");
    if (profile_.simulated != simulation_ || (profile_.simulated && output_enabled_))
      throw std::invalid_argument("simulated evidence cannot authorize physical actuator output");
    const std::filesystem::path path(device);
    const auto parent = path.parent_path().string();
    struct stat info {};
    if (!simulation_ && (::stat(device.c_str(), &info) != 0 || !S_ISCHR(info.st_mode) ||
                         ::access(device.c_str(), R_OK | W_OK) != 0))
      throw std::invalid_argument("accessible serial character device required");
    if (simulation_) {
      if (std::filesystem::exists(path) &&
          std::filesystem::canonical(path).string().rfind("/dev/pts/", 0) != 0)
        throw std::invalid_argument("software controller simulation requires a Linux PTY");
    } else if ((parent != "/dev/serial/by-path" && parent != "/dev/serial/by-id") ||
               device.find("UNCONFIGURED") != std::string::npos)
      throw std::invalid_argument("persistent serial identity required");
    if (manual_)
      manual_control_ = std::make_unique<flight::ManualReceiverControl>(profile_.control);
    else
      control_ = std::make_unique<flight::CleanflightControl>(profile_.control);
    link_ = std::make_unique<msp::SerialControl>(device, baud, simulation_);
    for (const auto& entry : profile_.expected_packets)
      queries_.push_back({entry.first, 2.0, 0});
    for (auto [command, period] : std::vector<std::pair<int, double>>{{msp::kRawImu, .02},
                                                                      {msp::kAttitude, .02},
                                                                      {msp::kStatus, .05},
                                                                      {msp::kRc, .05},
                                                                      {msp::kAnalog, .1}})
      queries_.push_back({static_cast<std::uint8_t>(command), period, 0});
    if (manual_)
      queries_.erase(std::remove_if(queries_.begin(), queries_.end(),
                                    [](const Query& q) { return q.command == msp::kRawImu; }),
                     queries_.end());
    status_ = create_publisher<std_msgs::msg::String>("flight/status", 10);
    active_ = create_publisher<std_msgs::msg::Bool>("flight/navigation_active",
                                                    rclcpp::QoS(1).transient_local().reliable());
    imu_ =
        create_publisher<sensor_msgs::msg::Imu>("flight/imu", rclcpp::SensorDataQoS().keep_last(4));
    operations_ = create_subscription<std_msgs::msg::String>(
        "flight/operator_request", 1,
        [this](std_msgs::msg::String::SharedPtr m) { request(m->data); });
    emergency_ = create_subscription<std_msgs::msg::Empty>(
        "flight/emergency_request", 1,
        [this](std_msgs::msg::Empty::SharedPtr) { request("EMERGENCY"); });
    authorization_ = create_subscription<std_msgs::msg::Bool>(
        "mission/operator_authorized", 1, [this](std_msgs::msg::Bool::SharedPtr m) {
          authorization_live_ = m->data;
          authorization_time_ = steady();
          if (control_)
            control_->authorize(m->data, authorization_time_);
        });
    if (manual_) {
      pilot_ = create_subscription<std_msgs::msg::String>(
          "flight/manual_pilot", 1, [this](std_msgs::msg::String::SharedPtr message) {
            try {
              const auto j = flight::Json::parse(message->data);
              const double age = now().seconds() - j.at("stamp").get<double>();
              if (!std::isfinite(age) || age < 0 || age > profile_.control.command_max_age ||
                  !authorization_live_ || steady() - authorization_time_ > .6)
                return;
              manual_control_->pilot(j.at("pilot").get<std::array<double, 4>>(), steady() - age);
            } catch (const std::exception&) {
            }
          });
    } else {
      odometry_ = create_subscription<nav_msgs::msg::Odometry>(
          "flight/odometry", rclcpp::SensorDataQoS().keep_last(2),
          [this](nav_msgs::msg::Odometry::SharedPtr m) { observe(*m); });
      if (ground_source_ == "range")
        range_ = create_subscription<sensor_msgs::msg::Range>(
            "flight/range", rclcpp::SensorDataQoS().keep_last(2),
            [this](sensor_msgs::msg::Range::SharedPtr m) {
              const double age = now().seconds() - rclcpp::Time(m->header.stamp).seconds();
              if (m->header.frame_id != "range_down" || age < 0 ||
                  age > profile_.control.state_max_age || !std::isfinite(m->range) ||
                  m->range < m->min_range || m->range > m->max_range)
                return;
              observation_.range = m->range;
              observation_.range_stamp = steady() - age;
              observation_.range_valid = true;
            });
      if (ground_source_ == "stereo")
        ground_ = create_subscription<flight_interfaces::msg::GroundObservation>(
            "perception/ground", rclcpp::SensorDataQoS().keep_last(2),
            [this](flight_interfaces::msg::GroundObservation::SharedPtr m) {
              const double age = now().seconds() - rclcpp::Time(m->header.stamp).seconds();
              observation_.range_valid =
                  m->valid && m->attitude_valid && m->mounting_verified &&
                  m->header.frame_id == "base_link" && std::isfinite(age) && age >= 0 &&
                  age <= profile_.control.state_max_age && std::isfinite(m->vertical_distance_m) &&
                  m->vertical_distance_m > .02 && m->vertical_distance_m <= 4 &&
                  std::isfinite(m->variance_m2) && m->variance_m2 > 0 &&
                  m->variance_m2 <= ground_max_variance_ && std::isfinite(m->inlier_fraction) &&
                  m->inlier_fraction >= .6 && m->inlier_fraction <= 1 && m->samples >= 60;
              if (observation_.range_valid) {
                observation_.range = m->vertical_distance_m;
                observation_.range_stamp = steady() - age;
              }
            });
      acceleration_ = create_subscription<flight_interfaces::msg::ControlCommand>(
          "control/acceleration", rclcpp::QoS(1).best_effort(),
          [this](flight_interfaces::msg::ControlCommand::SharedPtr m) {
            const double wall = now().seconds(), t = steady(),
                         stamp = rclcpp::Time(m->header.stamp).seconds();
            robotics::control::CommandSample sample{
                stamp,
                m->trajectory_id,
                {m->acceleration.x, m->acceleration.y, m->acceleration.z},
                m->braking,
                m->header.frame_id};
            if (!gate_.check_common(sample, wall).empty() || !m->heading_valid ||
                !std::isfinite(m->heading))
              return;
            if (control_->motion(sample.acceleration, m->heading, t - (wall - stamp), m->braking))
              gate_.commit(sample);
          });
      clearance_ = create_subscription<std_msgs::msg::String>(
          "flight/clearance", 1, [this](std_msgs::msg::String::SharedPtr m) {
            try {
              const auto j = flight::Json::parse(m->data);
              const double age = now().seconds() - j.at("stamp").get<double>();
              if (age < 0 || age > profile_.control.state_max_age)
                return;
              control_->clearance(j.at("takeoff").get<bool>(), j.at("landing").get<bool>(),
                                  j.at("rotation").get<bool>(), steady() - age);
            } catch (const std::exception&) {
            }
          });
      navigation_status_ = create_subscription<std_msgs::msg::String>(
          "mission/status", 10, [this](std_msgs::msg::String::SharedPtr m) {
            if (m->data.rfind("failed:", 0) == 0 && feedback_.armed)
              request("EMERGENCY");
          });
    }
    onboard_health_ = create_subscription<std_msgs::msg::String>(
        "flight/onboard_health", 1, [this](std_msgs::msg::String::SharedPtr m) {
          try {
            const auto j = flight::Json::parse(m->data);
            const double age = now().seconds() - j.at("stamp").get<double>();
            if (age < 0 || age > .5 || j.at("simulated").get<bool>() != simulation_)
              return;
            power_healthy_ = j.at("healthy").get<bool>();
            power_stamp_ = steady() - age;
          } catch (const std::exception&) {
          }
        });
    // Service serial replies independently of the 200 Hz control step. A 5 ms
    // request/reply polling quantum cannot sustain both 50 Hz IMU/attitude plus
    // status/configuration traffic and produces artificial IMU timestamp gaps.
    timer_ = create_wall_timer(1ms, [this] { tick(); });
  }

 private:
  bool evidence_allows_output() const {
    return profile_.recovery_blocker.empty() &&
           (profile_.missing_evidence.empty() || (manual_ && verification_));
  }
  void request(const std::string& operation) {
    last_operation_ = operation;
    if (manual_ && !evidence_allows_output() && operation != "EMERGENCY") {
      operation_accepted_ = false;
      operation_detail_ = !profile_.recovery_blocker.empty()
                              ? profile_.recovery_blocker
                              : "flight inhibited: complete listed evidence or explicitly select "
                                "propeller_free_verification with propellers removed";
      return;
    }
    operation_accepted_ =
        manual_ ? manual_control_->request(operation, steady(), feedback_, &operation_detail_)
                : control_->request(operation, steady(), observation_, feedback_);
  }
  struct Query {
    std::uint8_t command;
    double period, next;
  };
  static double steady() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }
  bool mode(std::uint8_t permanent) const {
    const auto& boxes = profile_.expected_packets.at(msp::kBoxIds);
    auto it = std::find(boxes.begin(), boxes.end(), permanent);
    return it != boxes.end() && (modes_ & (std::uint32_t(1) << std::distance(boxes.begin(), it)));
  }
  void observe(const nav_msgs::msg::Odometry& m) {
    const double stamp = rclcpp::Time(m.header.stamp).seconds(), age = now().seconds() - stamp;
    const auto& q = m.pose.pose.orientation;
    tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
    if (m.header.frame_id != "map" || m.child_frame_id != "base_link" || age < 0 ||
        age > profile_.control.state_max_age || stamp <= last_odometry_stamp_ ||
        !std::isfinite(orientation.length2()) || std::abs(orientation.length2() - 1) > 1e-4)
      return;
    last_odometry_stamp_ = stamp;
    tf2::Matrix3x3 rotation(orientation);
    rotation.getRPY(observation_.rpy[0], observation_.rpy[1], observation_.rpy[2]);
    observation_.position = {m.pose.pose.position.x, m.pose.pose.position.y,
                             m.pose.pose.position.z};
    const auto v = rotation * tf2::Vector3(m.twist.twist.linear.x, m.twist.twist.linear.y,
                                           m.twist.twist.linear.z);
    observation_.velocity = {v.x(), v.y(), v.z()};
    observation_.angular_velocity = {m.twist.twist.angular.x, m.twist.twist.angular.y,
                                     m.twist.twist.angular.z};
    observation_.position_variance =
        std::max({m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[14]});
    observation_.attitude_variance =
        std::max({m.pose.covariance[21], m.pose.covariance[28], m.pose.covariance[35]});
    observation_.localized =
        m.pose.covariance[0] > 0 && m.pose.covariance[7] > 0 && m.pose.covariance[14] > 0;
    observation_.attitude_valid =
        m.pose.covariance[21] > 0 && m.pose.covariance[28] > 0 && m.pose.covariance[35] > 0;
    observation_.stamp = steady() - age;
  }
  void packet(const msp::Packet& p, double t) {
    if (p.error) {
      configuration_fault_ = true;
      return;
    }
    if (p.command == msp::kSetRawRc) {
      if (p.payload.empty())
        ack_time_ = t;  // Transport ACK only; never ARM/landing confirmation.
      return;
    }
    if (pending_ != p.command || t - pending_time_ > .05)
      return;
    pending_ = -1;
    auto expected = profile_.expected_packets.find(p.command);
    if (expected != profile_.expected_packets.end()) {
      if (p.payload != expected->second)
        configuration_fault_ = true;
      else
        verified_[p.command] = t;
    }
    if (auto status = msp::decode_status(p, profile_.expected_packets.at(1)[2] == 39)) {
      modes_ = status->mode_flags;
      feedback_.stamp = t;
      feedback_.connected = true;
      feedback_.armed = mode(0);
      feedback_.angle_mode = mode(1);
      feedback_.failsafe = mode(27);
      arming_disable_flags_ = status->arming_disable_flags;
      accelerometer_present_ = status->sensor_flags & 1;
    }
    if (auto attitude = msp::decode_attitude(p)) {
      attitude_ = *attitude;
      attitude_time_ = t;
    }
    if (!manual_)
      if (auto imu = msp::decode_raw_imu(p))
        publish_imu(*imu, t);
    if (auto rc = msp::decode_rc(p)) {
      receiver_channels_ = *rc;
      receiver_time_ = t;
    }
    if (auto analog = msp::decode_analog(p)) {
      observation_.battery_voltage = analog->battery_raw * .1;
      battery_time_ = t;
    }
  }
  void publish_imu(const msp::RawImu& raw, double t) {
    if (t - attitude_time_ > profile_.control.feedback_max_age || configuration_fault_ ||
        verified_.size() != profile_.expected_packets.size())
      return;
    if (last_imu_publish_ > 0)
      maximum_imu_interval_ = std::max(maximum_imu_interval_, t - last_imu_publish_);
    last_imu_publish_ = t;
    sensor_msgs::msg::Imu m;
    m.header.stamp = now() - rclcpp::Duration::from_seconds(profile_.sample_latency);
    m.header.frame_id = "base_link";
    const auto& r = profile_.body_from_controller;
    tf2::Matrix3x3 body(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]);
    tf2::Quaternion q;
    // Cleanflight FRD Euler convention -> FLU; heading is relative, not magnetic north.
    q.setRPY(attitude_.radians[0], -attitude_.radians[1], -attitude_.radians[2]);
    tf2::Quaternion output;
    (tf2::Matrix3x3(q) * body.transpose()).getRotation(output);
    m.orientation.x = output.x();
    m.orientation.y = output.y();
    m.orientation.z = output.z();
    m.orientation.w = output.w();
    tf2::Vector3 a, g;
    for (int i = 0; i < 3; ++i) {
      a[i] = raw.acceleration[i] * profile_.acceleration_scale[i] - profile_.acceleration_bias[i];
      g[i] = raw.gyro[i] * profile_.gyro_scale[i] - profile_.gyro_bias[i];
    }
    a = body * a;
    g = body * g;
    m.linear_acceleration.x = a.x();
    m.linear_acceleration.y = a.y();
    m.linear_acceleration.z = a.z();
    m.angular_velocity.x = g.x();
    m.angular_velocity.y = g.y();
    m.angular_velocity.z = g.z();
    for (int i = 0; i < 3; ++i) {
      m.linear_acceleration_covariance[4 * i] = profile_.acceleration_variance;
      m.angular_velocity_covariance[4 * i] = profile_.angular_variance;
      m.orientation_covariance[4 * i] = profile_.attitude_variance;
    }
    imu_->publish(m);
  }
  void tick() {
    const double t = steady();
    if (!link_->connected() && t - reconnect_time_ > .5) {
      reconnect_time_ = t;
      verified_.clear();
      feedback_.connected = false;
      pending_ = -1;
      if (link_->open_port())
        for (auto& q : queries_)
          q.next = t;
    }
    for (int i = 0; i < 16; ++i) {
      auto p = link_->receive();
      if (!p)
        break;
      packet(*p, t);
    }
    if (pending_ >= 0 && t - pending_time_ > .05) {
      link_->close_port();
      feedback_.connected = false;
      pending_ = -1;
    }
    if (link_->connected() && pending_ < 0) {
      // Configuration inventories are lower priority than live telemetry.
      // Their old absolute deadlines must never cause a refresh burst to
      // withhold IMU samples. A genuinely overloaded bus still fails the
      // existing configuration-freshness gate rather than relaxing it.
      Query* live_due = nullptr;
      Query* inventory_due = nullptr;
      for (auto& query : queries_) {
        if (query.next > t)
          continue;
        auto*& candidate = query.period <= .1 ? live_due : inventory_due;
        if (!candidate || query.next < candidate->next)
          candidate = &query;
      }
      Query* due = live_due ? live_due : inventory_due;
      if (due && link_->query(due->command)) {
        pending_ = due->command;
        pending_time_ = t;
        due->next = t + due->period;
      }
    }
    if (t - last_control_step_ < .005)
      return;
    last_control_step_ = t;
    feedback_.connected =
        link_->connected() && t - feedback_.stamp < profile_.control.feedback_max_age;
    feedback_.identity_verified =
        verified_.size() == profile_.expected_packets.size() && !configuration_fault_;
    feedback_.settings_verified = feedback_.identity_verified;
    if (!manual_)
      feedback_.settings_verified &= power_healthy_ && t - power_stamp_ < .5;
    else
      feedback_.settings_verified &=
          accelerometer_present_ && t - attitude_time_ <= profile_.control.feedback_max_age;
    for (const auto& v : verified_)
      feedback_.settings_verified &= t - v.second < 5.;
    feedback_.independent_recovery_verified = feedback_.identity_verified;
    // This is the authenticated session lease, NOT fictitious independent RC readback.
    feedback_.pilot_enabled = authorization_live_ && t - authorization_time_ < .6;
    if (control_ && t - authorization_time_ > .6)
      control_->authorize(false, authorization_time_);
    auto result = manual_ ? manual_control_->update(t, feedback_)
                          : control_->update(t, observation_, feedback_);
    if (t - last_write_ >= .02) {
      last_write_ = t;
      if (result.channels && (output_enabled_ || simulation_) && feedback_.settings_verified &&
          evidence_allows_output()) {
        if (verification_)
          (*result.channels)[profile_.control.channel_map[3]] =
              std::min((*result.channels)[profile_.control.channel_map[3]],
                       profile_.verification_throttle_limit);
        if (!link_->write_channels(*result.channels))
          request("EMERGENCY");
        else {
          transmit_time_ = t;
          last_channels_ = *result.channels;
        }
      }
    }
    if (t - last_status_ < .05)
      return;
    last_status_ = t;
    std_msgs::msg::Bool active;
    active.data = result.navigation_active && (output_enabled_ || simulation_);
    active_->publish(active);
    const bool battery_valid = feedback_.connected && feedback_.identity_verified &&
                               t - battery_time_ <= profile_.control.feedback_max_age &&
                               observation_.battery_voltage > 0;
    flight::Json report{
        {"backend", "cleanflight_msp"},
        {"simulated", simulation_},
        {"hardware_output_enabled", output_enabled_},
        {"ready", result.ready && (output_enabled_ || simulation_) && evidence_allows_output()},
        {"connected", feedback_.connected},
        {"battery_voltage_valid", battery_valid},
        {"battery_voltage_v",
         battery_valid ? flight::Json(observation_.battery_voltage) : flight::Json(nullptr)},
        {"battery_age_s", t - battery_time_},
        {"identity_verified", feedback_.identity_verified},
        {"parameters_verified", feedback_.settings_verified},
        {"pilot_enabled", feedback_.pilot_enabled},
        {"pilot_enable_source",
         "authenticated session; independent recovery is commissioning evidence"},
        {"armed", feedback_.armed},
        {"arm_feedback_source", "MSP_STATUS ARM flag via MSP_BOXIDS"},
        {"ground", result.ground},
        {"ground_source", ground_source_ + "+state+stationary dwell estimate"},
        {"ground_physically_verified", false},
        {"airborne", result.airborne},
        {"navigation_active", result.navigation_active},
        {"phase", flight::phase_name(result.phase)},
        {"mode", result.phase == flight::FlightPhase::TakingOff ? "PI.TAKEOFF"
                 : result.phase == flight::FlightPhase::Landing ? "PI.LAND"
                                                                : "ANGLE"},
        {"takeoff_allowed", result.ready && result.ground},
        {"localization_valid",
         observation_.localized && t - observation_.stamp <= profile_.control.state_max_age},
        {"sensors_available",
         observation_.attitude_valid && t - observation_.stamp <= profile_.control.state_max_age},
        {"emergency", result.emergency},
        {"navigation_fault", result.phase == flight::FlightPhase::Fault},
        {"detail", result.detail},
        {"state_age_s", t - observation_.stamp},
        {"position", observation_.position},
        {"velocity", observation_.velocity},
        {"rpy", observation_.rpy},
        {"position_variance", observation_.position_variance},
        {"attitude_variance", observation_.attitude_variance},
        {"range_m",
         observation_.range_valid && t - observation_.range_stamp <= profile_.control.state_max_age
             ? flight::Json(observation_.range)
             : flight::Json(nullptr)},
        {"ground_observation_valid",
         observation_.range_valid &&
             t - observation_.range_stamp <= profile_.control.state_max_age},
        {"controller_arming_disable_flags", arming_disable_flags_},
        {"imu_age_s",
         last_imu_publish_ > 0 ? flight::Json(t - last_imu_publish_) : flight::Json(nullptr)},
        {"maximum_imu_interval_s", maximum_imu_interval_},
        {"range_age_s", t - observation_.range_stamp},
        {"last_transport_ack_age_s", ack_time_ > 0 ? t - ack_time_ : -1},
        {"blocked_reasons", result.ready ? "" : result.detail}};
    if (manual_) {
      report["operating_mode"] = "manual_stabilized";
      report["mode"] = "manual_stabilized";
      report["angle_mode"] = feedback_.angle_mode;
      const auto arming_reasons = msp::arming_disable_reasons(arming_disable_flags_);
      report["controller_arming_disable_reasons"] =
          feedback_.connected && profile_.expected_packets.at(1)[2] == 39
              ? flight::Json(arming_reasons)
              : flight::Json(nullptr);
      report["ground"] = nullptr;
      report["airborne"] = nullptr;
      report["ground_source"] = "operator touchdown confirmation only";
      report["takeoff_allowed"] = false;
      report["localization_valid"] = nullptr;
      report["sensors_available"] = accelerometer_present_;
      report["position"] = nullptr;
      report["velocity"] = nullptr;
      report["rpy"] = t - attitude_time_ <= profile_.control.feedback_max_age
                          ? flight::Json(attitude_.radians)
                          : flight::Json(nullptr);
      report["last_operation"] = last_operation_;
      report["operation_accepted"] = operation_accepted_;
      report["operation_guidance"] =
          operation_accepted_ ? "await FC STATUS confirmation" : operation_detail_;
      report["receiver_channels"] = t - receiver_time_ <= profile_.control.feedback_max_age
                                        ? flight::Json(receiver_channels_)
                                        : flight::Json(nullptr);
      report["commanded_pilot"] = manual_control_->commanded();
      report["transmitted_channels"] =
          transmit_time_ > 0 ? flight::Json(last_channels_) : flight::Json(nullptr);
      report["receiver_transmitting"] = result.channels.has_value() && t - transmit_time_ < .1;
      report["last_receiver_write_age_s"] =
          transmit_time_ > 0 ? flight::Json(t - transmit_time_) : flight::Json(nullptr);
      const bool identity_current = feedback_.connected && feedback_.identity_verified;
      report["firmware"] =
          identity_current ? flight::Json(profile_.expected_packets.at(3)) : flight::Json(nullptr);
      report["api"] =
          identity_current ? flight::Json(profile_.expected_packets.at(1)) : flight::Json(nullptr);
      report["firmware_variant"] = identity_current ? flight::Json("CLFL") : flight::Json(nullptr);
      report["controller_board"] = identity_current ? flight::Json("SRF3") : flight::Json(nullptr);
      report["onboard_health_current"] = t - power_stamp_ < .5;
      report["onboard_healthy"] =
          t - power_stamp_ < .5 ? flight::Json(power_healthy_) : flight::Json(nullptr);
      report["autonomous_requirements"] = "not applicable";
      report["recovery_policy"] = profile_.recovery_policy;
      report["recovery_policy_accepted"] = profile_.recovery_blocker.empty();
      report["missing_commissioning_evidence"] = profile_.missing_evidence;
      report["commissioning_complete"] = profile_.missing_evidence.empty();
      report["propeller_free_verification"] = verification_;
      report["verification_throttle_limit_us"] =
          verification_ ? flight::Json(profile_.verification_throttle_limit)
                        : flight::Json(nullptr);
      report["flight_authorized"] = output_enabled_ && profile_.missing_evidence.empty() &&
                                    profile_.recovery_blocker.empty() && !verification_ &&
                                    feedback_.pilot_enabled && result.ready;
      report["actuator_authority_acquired"] = transmit_time_ > 0;
      if (!profile_.missing_evidence.empty()) {
        report["blocked_reasons"] =
            "normal flight inhibited: missing commissioning evidence: " +
            flight::Json(profile_.missing_evidence).dump() +
            "; reuse actual existing results or perform propeller-free verification";
      }
      if (verification_) {
        report["detail"] =
            "PROPELLER-FREE VERIFICATION: receiver throttle capped at configured FC motor idle; "
            "normal flight disabled";
        report["blocked_reasons"] = "normal flight disabled during propeller-free verification";
      }
      if (!profile_.recovery_blocker.empty())
        report["blocked_reasons"] = profile_.recovery_blocker;
      if (!output_enabled_ && !simulation_) {
        report["blocked_reasons"] = "read-only controller connection; missing evidence: " +
                                    flight::Json(profile_.missing_evidence).dump() +
                                    "; for bench tests remove propellers and explicitly enable "
                                    "hardware_output_enabled and propeller_free_verification";
      }
      if (feedback_.connected && !feedback_.armed && !arming_reasons.empty()) {
        const auto native_reason =
            "Cleanflight arming disabled: " + flight::Json(arming_reasons).dump();
        report["blocked_reasons"] =
            report["blocked_reasons"].get<std::string>() + "; " + native_reason;
        if (last_operation_ == "ARM")
          report["operation_guidance"] =
              native_reason + "; " + (operation_accepted_ ? result.detail : operation_detail_);
      }
    }
    std_msgs::msg::String m;
    m.data = report.dump();
    status_->publish(m);
  }
  bool manual_{}, accelerometer_present_{}, operation_accepted_{};
  std::string last_operation_, operation_detail_;
  std::vector<std::uint16_t> receiver_channels_;
  double receiver_time_{-1e9};
  std::unique_ptr<flight::ManualReceiverControl> manual_control_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pilot_;
  double transmit_time_{};
  std::array<std::uint16_t, 8> last_channels_{};
  flight::CleanflightProfile profile_;
  std::unique_ptr<flight::CleanflightControl> control_;
  std::unique_ptr<msp::SerialControl> link_;
  flight::FlightObservation observation_;
  flight::CleanflightFeedback feedback_;
  robotics::control::CommandGate gate_;
  msp::Attitude attitude_;
  std::vector<Query> queries_;
  std::map<std::uint8_t, double> verified_;
  int pending_{-1};
  std::uint32_t modes_{};
  bool verification_{};
  bool output_enabled_{}, simulation_{}, configuration_fault_{}, authorization_live_{},
      power_healthy_{};
  double power_stamp_{-1e9};
  double battery_time_{-1e9};
  double pending_time_{}, reconnect_time_{}, attitude_time_{-1e9}, ack_time_{}, last_write_{},
      last_status_{};
  double authorization_time_{-1e9}, last_odometry_stamp_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr operations_, clearance_,
      navigation_status_, onboard_health_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr emergency_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr authorization_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_;
  rclcpp::Subscription<flight_interfaces::msg::GroundObservation>::SharedPtr ground_;
  std::string ground_source_;
  double ground_max_variance_{};
  std::uint32_t arming_disable_flags_{};
  double last_control_step_{}, last_imu_publish_{}, maximum_imu_interval_{};
  rclcpp::Subscription<flight_interfaces::msg::ControlCommand>::SharedPtr acceleration_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<CleanflightAdapter> adapter;
  try {
    adapter = std::make_shared<CleanflightAdapter>();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("cleanflight_adapter"),
                 "Initialization failed before actuator output: %s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  try {
    rclcpp::spin(adapter);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("cleanflight_adapter"),
                 "Runtime failure; controller recovery required: %s", e.what());
    rclcpp::shutdown();
    return 3;
  }
  rclcpp::shutdown();
  return 0;
}
