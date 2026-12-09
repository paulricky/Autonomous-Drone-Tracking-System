#include "robotics_core/cleanflight_control.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace robotics::flight {
namespace nav = navigation;
namespace {
bool fresh(double now, double stamp, double limit) {
  return std::isfinite(now) && std::isfinite(stamp) && now >= stamp && now - stamp <= limit;
}
bool positive(double x) {
  return std::isfinite(x) && x > 0;
}
bool flying(FlightPhase p) {
  return p == FlightPhase::TakingOff || p == FlightPhase::Hold || p == FlightPhase::Navigating ||
         p == FlightPhase::Landing || p == FlightPhase::Emergency;
}
}  // namespace
double wrap_angle(double a) {
  return std::remainder(a, 2 * 3.14159265358979323846);
}
bool CleanflightConfig::validate_receiver(std::string* reason) const {
  auto fail = [&](const char* text) {
    if (reason)
      *reason = text;
    return false;
  };
  if (!positive(feedback_max_age) || feedback_max_age > .25 || !positive(command_max_age) ||
      command_max_age > .25)
    return fail("receiver freshness limits must be positive and <= 0.25 seconds");
  const std::set<int> indices(channel_map.begin(), channel_map.end());
  if (indices.size() != 8 || *indices.begin() != 0 || *indices.rbegin() != 7)
    return fail("RX_MAP must be a permutation of eight channels");
  if (arm_aux < 4 || arm_aux > 7 || angle_aux < 4 || angle_aux > 7 || arm_aux == angle_aux ||
      arm_on == arm_off || idle_throttle < 900 || idle_throttle > 1100)
    return fail("distinct ARM/ANGLE AUX channels and low idle throttle required");
  for (auto value : {arm_on, arm_off, angle_on})
    if (value < 900 || value > 2100)
      return fail("AUX values outside receiver bounds");
  for (auto value : neutral)
    if (value < 900 || value > 2100)
      return fail("neutral outside receiver bounds");
  for (int i = 0; i < 3; ++i)
    if (neutral[i] < 1400 || neutral[i] > 1600)
      return fail("directional neutral must be within 1400..1600 microseconds");
  return true;
}

ManualReceiverControl::ManualReceiverControl(CleanflightConfig config)
    : config_(std::move(config)) {
  std::string reason;
  if (!config_.validate_receiver(&reason))
    throw std::invalid_argument(reason);
}
bool ManualReceiverControl::pilot(const std::array<double, 4>& input, double stamp) {
  if (!std::isfinite(stamp) || stamp <= stamp_)
    return false;
  for (int i = 0; i < 4; ++i)
    if (!std::isfinite(input[i]) || input[i] < (i == 3 ? 0. : -1.) || input[i] > 1.)
      return false;
  pilot_ = input;
  stamp_ = stamp;
  return true;
}
void ManualReceiverControl::stop(const std::string& reason) {
  if (!latched_)
    fault_ = reason;
  latched_ = true;
  arm_requested_ = false;
}
bool ManualReceiverControl::request(const std::string& operation, double now,
                                    const CleanflightFeedback& f, std::string* reason) {
  auto reject = [&](const char* text) {
    if (reason)
      *reason = text;
    return false;
  };
  if (operation == "EMERGENCY") {
    stop();
    return true;
  }
  if (!f.connected || !fresh(now, f.stamp, config_.feedback_max_age))
    return reject("controller status stale; wait for current FC feedback");
  if (!f.identity_verified || !f.settings_verified || f.failsafe)
    return reject("controller inventory/settings/failsafe not ready");
  if (!f.pilot_enabled)
    return reject("operator session lease absent; press S");
  if (!fresh(now, stamp_, config_.command_max_age))
    return reject("pilot input expired; restore fresh pilot input before requesting ARM/disarm");
  if (latched_)
    return reject("recovery latched; restart only after confirmed FC disarm");
  if (pilot_[3] != 0)
    return reject("reduce pilot throttle to zero before ARM/disarm");
  if (operation == "ARM" && !f.armed && !arm_requested_ && f.angle_mode &&
      (!was_armed_ || disarm_requested_)) {
    if (disarm_requested_)
      was_armed_ = false;
    arm_requested_ = true;
    disarm_requested_ = false;
    arm_time_ = now;
    return true;
  }
  // Explicit authenticated human touchdown confirmation; throttle alone is never ground evidence.
  if (operation == "DISARM_GROUNDED") {
    disarm_requested_ = true;
    arm_requested_ = false;
    return true;
  }
  return reject("ARM requires disarmed FC and ANGLE; repeated/pending transitions are inhibited");
}
FlightControlOutput ManualReceiverControl::update(double now, const CleanflightFeedback& f) {
  FlightControlOutput out;
  out.detail = "manual: enable session and send fresh pilot commands; throttle zero to arm";
  const bool healthy = fresh(now, f.stamp, config_.feedback_max_age) && f.connected &&
                       f.identity_verified && f.settings_verified && (!f.failsafe || !f.armed);
  const bool live = healthy && f.pilot_enabled && fresh(now, stamp_, config_.command_max_age);
  if ((arm_requested_ || was_armed_ || f.armed) && !live)
    stop(!healthy           ? "controller feedback/configuration lost"
         : !f.pilot_enabled ? "operator lease lost"
                            : "pilot input expired");
  if (f.armed && !arm_requested_ && !disarm_requested_)
    stop("unexpected FC arming; explicit restart required");
  if (arm_requested_ && !f.armed && (was_armed_ || now - arm_time_ > 2.))
    stop(was_armed_ ? "unexpected FC disarm" : "FC did not confirm ARM within two seconds");
  if (f.armed && !f.angle_mode)
    stop("FC ANGLE mode lost");
  was_armed_ |= f.armed;
  if (disarm_requested_ && !f.armed) {
    was_armed_ = false;
    disarm_requested_ = false;
  }
  out.ready = live && f.angle_mode && !f.failsafe && !latched_;
  out.phase = f.armed ? FlightPhase::Armed : FlightPhase::Disarmed;
  out.safe_to_shutdown = healthy && !f.armed;
  out.emergency = latched_;
  if (latched_) {
    out.phase = FlightPhase::Fault;
    out.detail =
        fault_ +
        "; receiver output stopped; native FC failsafe / physical recovery; restart disarmed";
    return out;
  }
  if (!live) {
    if (!f.connected)
      out.detail = "controller status stale: check persistent USB path and baud";
    else if (!f.identity_verified)
      out.detail =
          "inventory mismatch or incomplete: compare live firmware, UID and receiver settings";
    else if (!f.settings_verified)
      out.detail =
          "receiver inventory/ACC/attitude unavailable: verify accelerometer and ANGLE setup";
    else if (f.failsafe)
      out.detail = "controller failsafe active: recover and restart disarmed";
    else if (!f.pilot_enabled)
      out.detail = "operator authorization absent: connect Mac and press S";
    else
      out.detail = "pilot input stale: keep the operator application responsive";
    return out;
  }
  auto logical = config_.neutral;
  for (int i = 0; i < 3; ++i)
    logical[i] = std::lround(std::clamp(
        config_.neutral[i] + 500. * ((f.armed && arm_requested_) ? pilot_[i] : 0.), 1000., 2000.));
  logical[3] =
      std::lround(config_.idle_throttle +
                  (2000. - config_.idle_throttle) * ((f.armed && arm_requested_) ? pilot_[3] : 0.));
  logical[config_.arm_aux] = arm_requested_ ? config_.arm_on : config_.arm_off;
  logical[config_.angle_aux] = config_.angle_on;
  std::array<std::uint16_t, 8> wire{};
  for (int i = 0; i < 8; ++i)
    wire[config_.channel_map[i]] = logical[i];
  out.channels = wire;
  out.detail = f.armed ? "manual ANGLE: pilot controls throttle; neutral is leveling only"
                       : "manual receiver active; zero throttle and ANGLE required for ARM";
  if (arm_requested_ && !f.armed)
    out.phase = FlightPhase::Arming;
  return out;
}
bool CleanflightConfig::validate(std::string* reason) const {
  auto fail = [&](const char* text) {
    if (reason)
      *reason = text;
    return false;
  };
  for (double v : {max_tilt,
                   max_yaw_rate,
                   yaw_gain,
                   roll_us_per_rad,
                   pitch_us_per_rad,
                   yaw_us_per_rad_s,
                   state_max_age,
                   feedback_max_age,
                   command_max_age,
                   max_position_variance,
                   takeoff_height,
                   vertical_speed,
                   landing_speed,
                   ground_height,
                   ground_tolerance,
                   ground_speed,
                   ground_dwell,
                   operation_timeout,
                   max_acceleration,
                   max_jerk,
                   battery_min,
                   battery_max,
                   max_attitude_variance,
                   ground_angular_speed})
    if (!positive(v))
      return fail("missing measured control/envelope parameter");
  if (max_tilt >= .8 || state_max_age > .25 || feedback_max_age > .25 || command_max_age > .25 ||
      !std::isfinite(yaw_damping) || yaw_damping < 0 || battery_min >= battery_max ||
      ground_height <= .02 || ground_height > 4 || ground_tolerance >= ground_height ||
      ground_dwell < .5 || arm_aux < 4 || arm_aux > 7 || angle_aux < 4 || angle_aux > 7 ||
      arm_aux == angle_aux || arm_on == arm_off || arm_on < 900 || arm_on > 2100 || arm_off < 900 ||
      arm_off > 2100 || angle_on < 900 || angle_on > 2100 || idle_throttle < 900 ||
      idle_throttle > 1100)
    return fail("invalid control, ground detector or AUX configuration");
  if (std::abs(roll_sign) != 1 || std::abs(pitch_sign) != 1 || std::abs(yaw_sign) != 1)
    return fail("measured RC signs must each be +1 or -1");
  std::set<int> indices(channel_map.begin(), channel_map.end());
  if (indices.size() != 8 || *indices.begin() != 0 || *indices.rbegin() != 7)
    return fail("RC mapping must be a permutation of all eight channels");
  for (auto v : neutral)
    if (v < 900 || v > 2100)
      return fail("invalid neutral RC channel");
  if (throttle_us.size() < 3 || throttle_us.size() > 64 ||
      throttle_us.size() != specific_thrust.size())
    return fail("measured monotonic throttle/specific-thrust table required");
  bool gravity_covered = false;
  for (std::size_t i = 0; i < throttle_us.size(); ++i) {
    if (!std::isfinite(throttle_us[i]) || throttle_us[i] < idle_throttle || throttle_us[i] > 2000 ||
        !std::isfinite(specific_thrust[i]) || specific_thrust[i] < 0 ||
        (i &&
         (throttle_us[i] <= throttle_us[i - 1] || specific_thrust[i] <= specific_thrust[i - 1])))
      return fail("invalid thrust calibration table");
    gravity_covered |= specific_thrust[i] >= kGravity;
  }
  if (!gravity_covered || specific_thrust.front() > kGravity || !positive(hold_gains.kp) ||
      !positive(hold_gains.kd) || !positive(hold_gains.max_error) ||
      !positive(hold_gains.max_acceleration) || hold_gains.max_acceleration > max_acceleration ||
      !std::isfinite(hold_gains.ki) || hold_gains.ki < 0 ||
      !std::isfinite(hold_gains.integral_limit) || hold_gains.integral_limit < 0)
    return fail("thrust or regulator calibration does not cover hover/envelope");
  return true;
}
std::string phase_name(FlightPhase p) {
  switch (p) {
    case FlightPhase::Inhibited:
      return "inhibited";
    case FlightPhase::Grounded:
      return "grounded";
    case FlightPhase::Arming:
      return "arming_requested";
    case FlightPhase::Armed:
      return "armed_confirmed";
    case FlightPhase::TakingOff:
      return "taking_off";
    case FlightPhase::Hold:
      return "hold";
    case FlightPhase::Navigating:
      return "navigating";
    case FlightPhase::Landing:
      return "landing";
    case FlightPhase::Landed:
      return "landed_estimated";
    case FlightPhase::Disarming:
      return "disarming_requested";
    case FlightPhase::Disarmed:
      return "disarmed_confirmed";
    case FlightPhase::Emergency:
      return "emergency_recovery";
    case FlightPhase::Fault:
      return "fault_independent_recovery";
    case FlightPhase::ShutdownReady:
      return "shutdown_ready";
  }
  return "invalid";
}
CleanflightControl::CleanflightControl(CleanflightConfig c)
    : config_(std::move(c)), hold_(config_.hold_gains) {
  configured_ = config_.validate(&detail_);
}
void CleanflightControl::authorize(bool enabled, double now) {
  authorized_ = enabled && !recovery_latched_;
  authorization_stamp_ = now;
}
void CleanflightControl::clearance(bool takeoff, bool landing, bool rotation, double stamp) {
  if (!std::isfinite(stamp) || stamp <= clearance_stamp_)
    return;
  takeoff_clear_ = takeoff;
  landing_clear_ = landing;
  rotation_clear_ = rotation;
  clearance_stamp_ = stamp;
}
bool CleanflightControl::healthy(double now, const FlightObservation& s,
                                 const CleanflightFeedback& f) const {
  return configured_ && fresh(now, s.stamp, config_.state_max_age) && s.localized &&
         s.attitude_valid && nav::finite(s.position) && nav::finite(s.velocity) &&
         nav::finite(s.rpy) && nav::finite(s.angular_velocity) && positive(s.position_variance) &&
         s.position_variance <= config_.max_position_variance && positive(s.attitude_variance) &&
         s.attitude_variance <= config_.max_attitude_variance &&
         std::hypot(s.rpy[0], s.rpy[1]) <= config_.max_tilt &&
         fresh(now, f.stamp, config_.feedback_max_age) && f.connected && f.identity_verified &&
         f.settings_verified && !f.failsafe && f.independent_recovery_verified &&
         s.battery_voltage >= config_.battery_min && s.battery_voltage <= config_.battery_max;
}
bool CleanflightControl::grounded(double now, const FlightObservation& s) {
  const bool contact = s.range_valid && fresh(now, s.range_stamp, config_.state_max_age) &&
                       s.attitude_valid && s.localized &&
                       fresh(now, s.stamp, config_.state_max_age) && std::isfinite(s.range) &&
                       std::abs(s.range - config_.ground_height) < config_.ground_tolerance &&
                       std::abs(s.position[2]) < config_.ground_tolerance &&
                       nav::norm(s.velocity) < config_.ground_speed &&
                       nav::norm(s.angular_velocity) < config_.ground_angular_speed;
  if (!contact) {
    ground_since_ = -1;
    return false;
  }
  if (ground_since_ < 0)
    ground_since_ = now;
  return now - ground_since_ >= config_.ground_dwell;
}
void CleanflightControl::transition(FlightPhase p, double now, const FlightObservation& s) {
  hold_.reset();
  phase_ = p;
  phase_stamp_ = now;
  anchor_ = s.position;
  target_yaw_ = s.rpy[2];
  detail_ = phase_name(p);
}
bool CleanflightControl::request(const std::string& op, double now, const FlightObservation& s,
                                 const CleanflightFeedback& f) {
  const bool ground = grounded(now, s);
  if (op == "EMERGENCY" || op == "LAND") {
    recovery_latched_ = true;
    authorized_ = false;
    if (phase_ == FlightPhase::Fault)
      return true;
    if (!f.armed && ground)
      transition(FlightPhase::Disarmed, now, s);
    else if (phase_ != FlightPhase::Landing && phase_ != FlightPhase::Emergency &&
             phase_ != FlightPhase::Landed)
      transition(op == "LAND" ? FlightPhase::Landing : FlightPhase::Emergency, now, s);
    return true;
  }
  if (op == "DISARM") {
    if (!ground || !healthy(now, s, f))
      return false;
    transition(FlightPhase::Disarming, now, s);
    return true;
  }
  if (op == "QUIT") {
    if (ground && !f.armed && healthy(now, s, f))
      transition(FlightPhase::ShutdownReady, now, s);
    else
      return request("LAND", now, s, f);
    return true;
  }
  if (op == "HOLD" && flying(phase_) && !recovery_latched_ && healthy(now, s, f)) {
    transition(FlightPhase::Hold, now, s);
    return true;
  }
  if (!healthy(now, s, f) || !authorized_ || !f.pilot_enabled || recovery_latched_ ||
      !fresh(now, authorization_stamp_, .6))
    return false;
  if (op == "ARM" && ground && !f.armed && takeoff_clear_ && rotation_clear_ &&
      fresh(now, clearance_stamp_, config_.state_max_age) &&
      (phase_ == FlightPhase::Grounded || phase_ == FlightPhase::Disarmed)) {
    transition(FlightPhase::Arming, now, s);
    return true;
  }
  if (op == "TAKEOFF" && ground && f.armed && f.angle_mode && phase_ == FlightPhase::Armed &&
      !takeoff_sent_ && takeoff_clear_ && fresh(now, clearance_stamp_, config_.state_max_age)) {
    takeoff_sent_ = true;
    transition(FlightPhase::TakingOff, now, s);
    return true;
  }
  return false;
}
bool CleanflightControl::motion(const Vec3& a, double yaw, double stamp, bool braking) {
  if (!nav::finite(a) || !std::isfinite(yaw) || !std::isfinite(stamp) || stamp <= motion_stamp_ ||
      nav::norm(a) > config_.max_acceleration || recovery_latched_ || (!authorized_ && !braking) ||
      (phase_ != FlightPhase::Hold && phase_ != FlightPhase::Navigating))
    return false;
  acceleration_ = a;
  target_yaw_ = wrap_angle(yaw);
  motion_stamp_ = stamp;
  brake_requested_ = braking;
  if (!braking)
    phase_ = FlightPhase::Navigating;
  return true;
}
std::optional<std::array<std::uint16_t, 8>> CleanflightControl::mix(const Vec3& acceleration,
                                                                    double yaw,
                                                                    const FlightObservation& s,
                                                                    double dt) {
  auto a = acceleration;
  const auto delta = nav::sub(a, previous_acceleration_);
  if (nav::norm(delta) > config_.max_jerk * dt)
    a = nav::add(previous_acceleration_, nav::mul(delta, config_.max_jerk * dt / nav::norm(delta)));
  previous_acceleration_ = a;
  const double c = std::cos(s.rpy[2]), sn = std::sin(s.rpy[2]);
  const double x = c * a[0] + sn * a[1], y = -sn * a[0] + c * a[1], z = a[2] + kGravity;
  if (z <= 0)
    return std::nullopt;
  const double roll = std::atan2(-y, z), pitch = std::atan2(x, std::hypot(y, z));
  if (std::hypot(roll, pitch) > config_.max_tilt)
    return std::nullopt;
  const double thrust = std::sqrt(x * x + y * y + z * z);
  const auto& table = config_.specific_thrust;
  if (thrust < table.front() || thrust > table.back())
    return std::nullopt;
  auto it = std::lower_bound(table.begin(), table.end(), thrust);
  auto i = std::max<std::size_t>(1, it - table.begin());
  const double alpha = (thrust - table[i - 1]) / (table[i] - table[i - 1]);
  const double throttle =
      config_.throttle_us[i - 1] + alpha * (config_.throttle_us[i] - config_.throttle_us[i - 1]);
  const double yaw_error = wrap_angle(yaw - s.rpy[2]);
  if (std::abs(yaw_error) > .03 && !rotation_clear_)
    return std::nullopt;
  const double rate =
      std::clamp(config_.yaw_gain * yaw_error - config_.yaw_damping * s.angular_velocity[2],
                 -config_.max_yaw_rate, config_.max_yaw_rate);
  auto logical = config_.neutral;
  const double values[] = {logical[0] + config_.roll_sign * roll * config_.roll_us_per_rad,
                           logical[1] + config_.pitch_sign * pitch * config_.pitch_us_per_rad,
                           logical[2] + config_.yaw_sign * rate * config_.yaw_us_per_rad_s,
                           throttle};
  for (int j = 0; j < 4; ++j) {
    if (!std::isfinite(values[j]) || values[j] < 1000 || values[j] > 2000)
      return std::nullopt;
    logical[j] = static_cast<std::uint16_t>(std::lround(values[j]));
  }
  logical[config_.arm_aux] = config_.arm_on;
  logical[config_.angle_aux] = config_.angle_on;
  std::array<std::uint16_t, 8> wire{};
  for (int j = 0; j < 8; ++j)
    wire[config_.channel_map[j]] = logical[j];
  return wire;
}
FlightControlOutput CleanflightControl::update(double now, const FlightObservation& s,
                                               const CleanflightFeedback& f) {
  FlightControlOutput out;
  const bool ground = configured_ && grounded(now, s);
  const bool health = healthy(now, s, f);
  const double dt = last_update_ < 0 ? .02 : now - last_update_;
  if (!std::isfinite(dt) || dt <= 0 || dt > config_.feedback_max_age) {
    if (last_update_ >= 0 && (f.armed || previously_armed_)) {
      recovery_latched_ = true;
      transition(FlightPhase::Fault, now, s);
      detail_ = "control deadline missed; independent FC failsafe required";
    }
  }
  last_update_ = now;
  if (phase_ != FlightPhase::Fault && (f.armed || previously_armed_) &&
      (!health || (phase_ == FlightPhase::Inhibited))) {
    recovery_latched_ = true;
    transition(FlightPhase::Fault, now, s);
    detail_ = "feedback/state/pilot/identity lost; MSP output stopped for commissioned FC failsafe";
  }
  previously_armed_ |= f.armed;
  if (flying(phase_) && !fresh(now, clearance_stamp_, config_.state_max_age)) {
    recovery_latched_ = true;
    transition(FlightPhase::Fault, now, s);
    detail_ = "observable clearance expired; independent recovery required";
  }
  if (previously_armed_ && flying(phase_) && (!f.armed || !f.angle_mode) && !ground) {
    recovery_latched_ = true;
    transition(FlightPhase::Fault, now, s);
    detail_ = "ARM/ANGLE feedback changed in flight; independent recovery owns control";
  }
  if (phase_ == FlightPhase::Inhibited && health && ground && !f.armed)
    transition(FlightPhase::Grounded, now, s);
  if (phase_ == FlightPhase::Arming && f.armed && f.angle_mode && health)
    transition(FlightPhase::Armed, now, s);
  if (phase_ == FlightPhase::Disarming && !f.armed && ground && health)
    transition(FlightPhase::Disarmed, now, s);
  if ((phase_ == FlightPhase::Arming || phase_ == FlightPhase::Disarming || flying(phase_)) &&
      now - phase_stamp_ > config_.operation_timeout && phase_ != FlightPhase::Hold &&
      phase_ != FlightPhase::Navigating) {
    recovery_latched_ = true;
    transition(FlightPhase::Fault, now, s);
    detail_ = "operation timed out without measured completion; independent recovery required";
  }
  // A deliberate Space revokes navigation while retaining controlled hold.
  // Gateway loss separately sends E; loss of the gateway process expires this lease.
  if (flying(phase_) && !recovery_latched_ && !fresh(now, authorization_stamp_, .6)) {
    recovery_latched_ = true;
    transition(FlightPhase::Emergency, now, s);
  }
  if (phase_ == FlightPhase::Navigating && !fresh(now, motion_stamp_, config_.command_max_age))
    transition(FlightPhase::Hold, now, s);
  if (brake_requested_ && phase_ == FlightPhase::Navigating) {
    const double yaw = target_yaw_;
    transition(FlightPhase::Hold, now, s);
    target_yaw_ = yaw;
  }
  brake_requested_ = false;
  if ((phase_ == FlightPhase::Landing || phase_ == FlightPhase::Emergency) && ground)
    transition(FlightPhase::Landed, now, s);
  if (health && phase_ != FlightPhase::Fault && phase_ != FlightPhase::Inhibited &&
      phase_ != FlightPhase::ShutdownReady && fresh(now, clearance_stamp_, config_.state_max_age)) {
    if (flying(phase_) && f.armed && f.angle_mode) {
      Vec3 a{};
      if (phase_ == FlightPhase::TakingOff)
        anchor_[2] = std::min(config_.takeoff_height, anchor_[2] + config_.vertical_speed * dt);
      if (phase_ == FlightPhase::Landing || phase_ == FlightPhase::Emergency) {
        if (!landing_clear_) {
          transition(FlightPhase::Fault, now, s);
          detail_ = "landing clearance unavailable; independent recovery required";
        } else
          anchor_[2] = std::max(0., anchor_[2] - config_.landing_speed * dt);
      }
      if (phase_ == FlightPhase::Navigating)
        a = acceleration_;
      else if (auto command = hold_.update(now, {anchor_, {}, {}, now},
                                           {s.position, s.velocity, s.stamp, s.localized}))
        a = command->acceleration;
      else {
        transition(FlightPhase::Fault, now, s);
        detail_ = "hold/vertical regulator rejected state";
      }
      if (phase_ != FlightPhase::Fault) {
        out.channels = mix(a, target_yaw_, s, dt);
        if (!out.channels) {
          transition(FlightPhase::Fault, now, s);
          recovery_latched_ = true;
          detail_ = "physical attitude/thrust/yaw envelope rejected";
        }
      }
      if (phase_ == FlightPhase::TakingOff &&
          std::abs(s.position[2] - config_.takeoff_height) < config_.ground_tolerance &&
          std::abs(s.velocity[2]) < config_.ground_speed)
        transition(FlightPhase::Hold, now, s);
    } else if (ground &&
               (authorized_ || phase_ == FlightPhase::Arming || phase_ == FlightPhase::Armed ||
                phase_ == FlightPhase::Disarming || phase_ == FlightPhase::Landed)) {
      auto logical = config_.neutral;
      logical[3] = config_.idle_throttle;
      logical[config_.arm_aux] = phase_ == FlightPhase::Arming || phase_ == FlightPhase::Armed ||
                                         (phase_ == FlightPhase::Landed && f.armed)
                                     ? config_.arm_on
                                     : config_.arm_off;
      logical[config_.angle_aux] = config_.angle_on;
      std::array<std::uint16_t, 8> wire{};
      for (int j = 0; j < 8; ++j)
        wire[config_.channel_map[j]] = logical[j];
      out.channels = wire;
    }
  }
  out.phase = phase_;
  out.ground = ground;
  out.airborne = f.armed && !ground;
  out.ready = health && ground && !recovery_latched_ && phase_ != FlightPhase::Fault &&
              takeoff_clear_ && rotation_clear_ &&
              fresh(now, clearance_stamp_, config_.state_max_age);
  // Flight readiness remains meaningful after takeoff, with ground reported separately.
  if (health && flying(phase_) && !recovery_latched_)
    out.ready = true;
  if (phase_ == FlightPhase::Inhibited && ground && !f.armed && authorized_ && !recovery_latched_) {
    auto startup = f;
    startup.failsafe = false;
    // Explicit S may prime RX_MSP while positively grounded and disarmed.
    // The AUX arm channel remains OFF. A is still a separate guarded request.
    if (healthy(now, s, startup) && fresh(now, authorization_stamp_, .6)) {
      auto logical = config_.neutral;
      logical[3] = config_.idle_throttle;
      logical[config_.arm_aux] = config_.arm_off;
      logical[config_.angle_aux] = config_.angle_on;
      std::array<std::uint16_t, 8> wire{};
      for (int i = 0; i < 8; ++i)
        wire[config_.channel_map[i]] = logical[i];
      out.channels = wire;
    }
  }
  out.navigation_active = health &&
                          (phase_ == FlightPhase::Hold || phase_ == FlightPhase::Navigating) &&
                          !recovery_latched_;
  out.emergency = recovery_latched_;
  out.detail = detail_;
  if (!out.ready && !recovery_latched_ && !flying(phase_) && phase_ != FlightPhase::Fault) {
    if (!health)
      out.detail =
          "health gate: inspect fresh localization/covariance, controller identity/settings, "
          "telemetry and power";
    else if (!ground)
      out.detail =
          "ground gate: require valid fresh ground observation, zero-origin stationary state and "
          "contact dwell";
    else if (!fresh(now, clearance_stamp_, config_.state_max_age))
      out.detail =
          "clearance stale/unavailable: inspect current perception map and verified launch/turn "
          "volume";
    else if (!takeoff_clear_ || !rotation_clear_)
      out.detail = "clearance gate: launch or turning volume is not verified clear";
  }
  out.safe_to_shutdown = health && ground && !f.armed &&
                         (phase_ == FlightPhase::Disarmed || phase_ == FlightPhase::ShutdownReady);
  return out;
}
}  // namespace robotics::flight
