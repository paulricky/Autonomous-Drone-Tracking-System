#pragma once

#include <array>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "robotics_core/navigation_types.hpp"
#include "robotics_core/trajectory_tracker.hpp"

namespace robotics::flight {
using navigation::Vec3;
constexpr double kGravity = 9.80665;
double wrap_angle(double radians);

// All vehicle/RC response values come from commissioning, never simulator defaults.
struct CleanflightConfig {
  double max_tilt{}, max_yaw_rate{}, yaw_gain{}, yaw_damping{};
  double roll_us_per_rad{}, pitch_us_per_rad{}, yaw_us_per_rad_s{};
  double roll_sign{}, pitch_sign{}, yaw_sign{};
  double state_max_age{}, feedback_max_age{}, command_max_age{}, max_position_variance{};
  double takeoff_height{}, vertical_speed{}, landing_speed{}, ground_height{}, ground_tolerance{};
  double ground_speed{}, ground_dwell{}, operation_timeout{}, max_acceleration{}, max_jerk{};
  double battery_min{}, battery_max{};
  double max_attitude_variance{}, ground_angular_speed{};
  std::array<int, 8> channel_map{};  // Logical roll,pitch,yaw,throttle,AUX1..4 -> wire index.
  std::array<std::uint16_t, 8> neutral{};
  int arm_aux{-1}, angle_aux{-1};
  std::uint16_t arm_on{}, arm_off{}, angle_on{}, idle_throttle{};
  std::vector<double> throttle_us, specific_thrust;  // Measured m/s², at the commissioned voltage.
  control::TrackerConfig hold_gains;
  bool validate(std::string* reason = nullptr) const;
  bool validate_receiver(std::string* reason = nullptr) const;
};
struct FlightObservation {
  Vec3 position{}, velocity{}, rpy{}, angular_velocity{};
  double stamp{}, position_variance{}, attitude_variance{}, range{}, range_stamp{},
      battery_voltage{};
  bool localized{}, attitude_valid{}, range_valid{};
};
struct CleanflightFeedback {
  double stamp{};
  bool connected{}, identity_verified{}, settings_verified{}, armed{}, angle_mode{}, failsafe{};
  bool pilot_enabled{}, independent_recovery_verified{};
};
struct CleanflightProfile {
  CleanflightConfig control;
  bool simulated{};
  std::string recovery_policy, recovery_blocker;
  std::vector<std::string> missing_evidence;
  std::uint16_t verification_throttle_limit{};
  std::map<std::uint8_t, std::vector<std::uint8_t>> expected_packets;
  Vec3 acceleration_scale{}, gyro_scale{}, acceleration_bias{}, gyro_bias{};
  std::array<double, 9> body_from_controller{};
  double acceleration_variance{}, angular_variance{}, attitude_variance{}, timestamp_uncertainty{},
      sample_latency{};
  static CleanflightProfile load(const nlohmann::json&, bool manual = false,
                                 bool allow_incomplete_manual_evidence = false);
};
enum class FlightPhase {
  Inhibited,
  Grounded,
  Arming,
  Armed,
  TakingOff,
  Hold,
  Navigating,
  Landing,
  Landed,
  Disarming,
  Disarmed,
  Emergency,
  Fault,
  ShutdownReady
};
std::string phase_name(FlightPhase);
struct FlightControlOutput {
  std::optional<std::array<std::uint16_t, 8>> channels;
  FlightPhase phase{FlightPhase::Inhibited};
  bool ready{}, ground{}, airborne{}, navigation_active{}, emergency{}, safe_to_shutdown{};
  std::string detail;
};

// Pilot RC source only; stabilization and mixing remain in Cleanflight.
class ManualReceiverControl {
 public:
  explicit ManualReceiverControl(CleanflightConfig);
  bool pilot(const std::array<double, 4>& roll_pitch_yaw_throttle, double stamp);
  bool request(const std::string&, double now, const CleanflightFeedback&,
               std::string* reason = nullptr);
  FlightControlOutput update(double now, const CleanflightFeedback&);
  void stop(const std::string& reason = "operator emergency");
  const std::array<double, 4>& commanded() const {
    return pilot_;
  }

 private:
  CleanflightConfig config_;
  std::array<double, 4> pilot_{};
  double stamp_{-1e9}, arm_time_{};
  bool arm_requested_{}, disarm_requested_{}, was_armed_{}, latched_{};
  std::string fault_;
};

// Sole physical actuator policy. Serial acknowledgements never change flight state.
// The FC's ARM/ANGLE status bits and commissioned ground detector do that.
class CleanflightControl {
 public:
  explicit CleanflightControl(CleanflightConfig);
  void authorize(bool enabled, double now);
  void clearance(bool takeoff, bool landing, bool rotation, double stamp);
  bool request(const std::string& operation, double now, const FlightObservation&,
               const CleanflightFeedback&);
  bool motion(const Vec3& acceleration, double yaw, double stamp, bool braking);
  FlightControlOutput update(double now, const FlightObservation&, const CleanflightFeedback&);
  FlightPhase phase() const {
    return phase_;
  }
  bool latched() const {
    return recovery_latched_;
  }

 private:
  bool healthy(double now, const FlightObservation&, const CleanflightFeedback&) const;
  bool grounded(double now, const FlightObservation&);
  void transition(FlightPhase, double now, const FlightObservation&);
  std::optional<std::array<std::uint16_t, 8>> mix(const Vec3&, double yaw, const FlightObservation&,
                                                  double dt);
  CleanflightConfig config_;
  control::TrajectoryTracker hold_;
  FlightPhase phase_{FlightPhase::Inhibited};
  Vec3 anchor_{}, acceleration_{}, previous_acceleration_{};
  double target_yaw_{}, motion_stamp_{-1}, authorization_stamp_{-1}, phase_stamp_{};
  double ground_since_{-1}, last_update_{-1}, clearance_stamp_{-1};
  bool configured_{}, authorized_{}, recovery_latched_{}, takeoff_sent_{}, previously_armed_{};
  bool takeoff_clear_{}, landing_clear_{}, rotation_clear_{};
  bool brake_requested_{};
  std::string detail_{"actuators inhibited; commissioning and feedback required"};
};
}  // namespace robotics::flight
