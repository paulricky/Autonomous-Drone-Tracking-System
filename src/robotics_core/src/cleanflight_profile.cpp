#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>

#include "robotics_core/cleanflight_control.hpp"
#include "robotics_core/msp_serial.hpp"

namespace robotics::flight {
CleanflightProfile CleanflightProfile::load(const nlohmann::json& record, bool manual,
                                            bool allow_incomplete_manual_evidence) {
  CleanflightProfile p;
  if (record.at("schema") != 1 || record.at("firmware_family") != "Cleanflight" ||
      record.at("controller_board") != "SPRACINGF3_ACRO")
    throw std::invalid_argument("unsupported Cleanflight commissioning schema/board");
  for (const auto* key :
       {"technician", "firmware_source", "rc_input_and_channel_map_test", "angle_mode_test",
        "aux_arm_test", "ground_detector_test", "serial_loss_failsafe_test",
        "process_loss_failsafe_test", "independent_recovery_test", "thrust_and_voltage_test",
        "imu_axis_scale_bias_test", "timing_test", "takeoff_landing_clearance_test"}) {
    if (manual &&
        (std::string(key) == "ground_detector_test" ||
         std::string(key) == "thrust_and_voltage_test" ||
         std::string(key) == "imu_axis_scale_bias_test" || std::string(key) == "timing_test" ||
         std::string(key) == "takeoff_landing_clearance_test"))
      continue;
    if (!record.contains("evidence") || !record.at("evidence").is_object() ||
        !record.at("evidence").contains(key) || !record.at("evidence").at(key).is_string() ||
        record.at("evidence").at(key).get<std::string>().size() < 8) {
      if (!manual || !allow_incomplete_manual_evidence)
        throw std::invalid_argument(std::string("commissioning evidence missing: ") + key);
      p.missing_evidence.emplace_back(key);
    }
  }
  p.simulated = record.at("simulated").get<bool>();
  const auto& j = record.at("control");
  if (!manual) {
#define LOAD(name) p.control.name = j.at(#name).get<double>()
    LOAD(max_tilt);
    LOAD(max_yaw_rate);
    LOAD(yaw_gain);
    LOAD(yaw_damping);
    LOAD(roll_us_per_rad);
    LOAD(pitch_us_per_rad);
    LOAD(yaw_us_per_rad_s);
    LOAD(roll_sign);
    LOAD(pitch_sign);
    LOAD(yaw_sign);
    LOAD(state_max_age);
    LOAD(feedback_max_age);
    LOAD(command_max_age);
    LOAD(max_position_variance);
    LOAD(takeoff_height);
    LOAD(vertical_speed);
    LOAD(landing_speed);
    LOAD(ground_height);
    LOAD(ground_tolerance);
    LOAD(ground_speed);
    LOAD(ground_dwell);
    LOAD(operation_timeout);
    LOAD(max_acceleration);
    LOAD(max_jerk);
    LOAD(battery_min);
    LOAD(battery_max);
    LOAD(max_attitude_variance);
    LOAD(ground_angular_speed);
#undef LOAD
  } else {
    p.control.feedback_max_age = j.at("feedback_max_age");
    p.control.command_max_age = j.at("command_max_age");
  }
  p.control.channel_map = j.at("channel_map").get<std::array<int, 8>>();
  auto rc_value = [](const nlohmann::json& value) {
    if (!value.is_number_integer() || value.get<std::int64_t>() < 900 ||
        value.get<std::int64_t>() > 2100)
      throw std::invalid_argument("RC values must be integral microseconds in [900,2100]");
    return value.get<std::uint16_t>();
  };
  if (!j.at("neutral").is_array() || j.at("neutral").size() != 8)
    throw std::invalid_argument("eight neutral channels required");
  for (std::size_t i = 0; i < 8; ++i)
    p.control.neutral[i] = rc_value(j.at("neutral")[i]);
  p.control.arm_aux = j.at("arm_aux").get<int>();
  p.control.angle_aux = j.at("angle_aux").get<int>();
  p.control.arm_on = rc_value(j.at("arm_on"));
  p.control.arm_off = rc_value(j.at("arm_off"));
  p.control.angle_on = rc_value(j.at("angle_on"));
  p.control.idle_throttle = rc_value(j.at("idle_throttle"));
  if (!manual) {
    p.control.throttle_us = j.at("throttle_us").get<std::vector<double>>();
    p.control.specific_thrust = j.at("specific_thrust").get<std::vector<double>>();
    const auto& g = j.at("hold_gains");
    p.control.hold_gains = {g.at("kp"),
                            g.at("kd"),
                            p.control.max_acceleration,
                            g.at("max_error"),
                            p.control.state_max_age,
                            g.at("ki"),
                            g.at("integral_limit")};
  }
  std::string error;
  if (!(manual ? p.control.validate_receiver(&error) : p.control.validate(&error)))
    throw std::invalid_argument(error);
  for (auto it = record.at("expected_packets").begin(); it != record.at("expected_packets").end();
       ++it) {
    std::size_t end{};
    int command = std::stoi(it.key(), &end);
    if (end != it.key().size() || command < 0 || command > 255 ||
        !msp::SerialControl::read_only_command(command))
      throw std::invalid_argument("commissioning snapshot includes non-read-only MSP operation");
    const auto data = it.value().get<std::string>();
    if (data.empty() || data.size() > 510 || data.size() % 2)
      throw std::invalid_argument("invalid MSP snapshot length");
    std::vector<std::uint8_t> bytes;
    for (std::size_t i = 0; i < data.size(); i += 2) {
      if (!std::isxdigit(static_cast<unsigned char>(data[i])) ||
          !std::isxdigit(static_cast<unsigned char>(data[i + 1])))
        throw std::invalid_argument("invalid hexadecimal MSP snapshot");
      bytes.push_back(static_cast<std::uint8_t>(std::stoul(data.substr(i, 2), nullptr, 16)));
    }
    p.expected_packets.emplace(command, std::move(bytes));
  }
  for (int command : {1, 2, 3, 4, 34, 36, 44, 59, 64, 75, 77, 111, 119, 125, 160})
    if (!p.expected_packets.count(command))
      throw std::invalid_argument(
          "complete identity, AUX, RX, scaling and failsafe snapshots required");
  const auto& api = p.expected_packets.at(1);
  const auto& board = p.expected_packets.at(4);
  const bool legacy = api == std::vector<std::uint8_t>({0, 1, 19}) &&
                      p.expected_packets.at(3) == std::vector<std::uint8_t>({1, 13, 0});
  const bool current = api == std::vector<std::uint8_t>({0, 1, 39}) &&
                       p.expected_packets.at(3) == std::vector<std::uint8_t>({2, 4, 1});
  if ((!legacy && !current) ||
      p.expected_packets.at(2) != std::vector<std::uint8_t>({'C', 'L', 'F', 'L'}) ||
      (legacy ? board.size() != 6 : board.size() < 9 || board.size() > 64) ||
      std::string(board.begin(), board.begin() + 4) != "SRF3" ||
      p.expected_packets.at(160).size() != 12)
    throw std::invalid_argument(
        "supported SRF3 profiles: Cleanflight 1.13/API 1.19 or 2.4.1/API 1.39");
  if (current) {
    // CLFL_v2.4.1 src/main/interface/msp.c: length-prefixed target/board/manufacturer.
    std::size_t offset = 8;
    for (int field = 0; field < 3; ++field) {
      if (offset >= board.size())
        throw std::invalid_argument("truncated Cleanflight board identity");
      const auto length = board[offset++];
      if (offset + length > board.size() ||
          (field == 0 &&
           std::string(board.begin() + offset, board.begin() + offset + length) != "SPRACINGF3"))
        throw std::invalid_argument("unsupported Cleanflight target identity");
      offset += length;
    }
    if (offset != board.size())
      throw std::invalid_argument("unsupported Cleanflight board identity extension");
  }
  if (std::all_of(p.expected_packets.at(160).begin(), p.expected_packets.at(160).end(),
                  [](auto v) { return v == 0; }) ||
      p.expected_packets.at(44).size() != (legacy ? 12 : 23) ||
      p.expected_packets.at(59).size() != 1 || p.expected_packets.at(75).size() != 8 ||
      (legacy ? p.expected_packets.at(77).size() != 24 : p.expected_packets.at(77).size() != 54) ||
      p.expected_packets.at(111).size() != (legacy ? 11 : 14) ||
      p.expected_packets.at(125).size() != 5)
    throw std::invalid_argument("unsupported or incomplete firmware packet layout");
  if (legacy && (!p.expected_packets.count(114) || p.expected_packets.at(114).size() != 22))
    throw std::invalid_argument("legacy firmware requires the MSP_MISC snapshot");
  if (current && (!p.expected_packets.count(32) || p.expected_packets.at(32).size() != 7 ||
                  !p.expected_packets.count(131) || p.expected_packets.at(131).size() != 6 ||
                  (!manual && p.expected_packets.at(32)[5] != 1)))
    throw std::invalid_argument(
        "Cleanflight 2.4 requires motor bounds and enabled ADC battery monitoring snapshots");
  const auto& failsafe = p.expected_packets.at(75);
  const bool timed_landing =
      failsafe[0] != 0 && failsafe[1] != 0 && failsafe[4] == 0 && failsafe[7] == 0;
  const bool native_drop = failsafe[0] != 0 && failsafe[4] == 0 && failsafe[7] == 1;
  p.recovery_policy = timed_landing ? "native_timed_landing"
                      : native_drop ? "native_drop"
                                    : "unsupported";
  if (!manual && !timed_landing)
    throw std::invalid_argument("bounded timed landing failsafe required; KILL/DROP not supported");
  if (manual && !timed_landing && !native_drop) {
    p.recovery_blocker =
        "manual output requires native LAND or DROP with nonzero detection delay and no KILL "
        "switch; verify serial/process-loss and independent physical recovery";
    if (!allow_incomplete_manual_evidence)
      throw std::invalid_argument(p.recovery_blocker);
  }
  const auto& features = p.expected_packets.at(36);
  if (features.size() != 4 || !(features[1] & 0x40) ||
      (legacy && (!(features[1] & 1) || (!manual && !(features[0] & 2)))) || (features[0] & 9) ||
      (features[1] & 0x30) || (current && (features[3] & 2)) ||
      p.expected_packets.at(64).size() != 8)
    throw std::invalid_argument("verified RX_MSP and eight-channel mapping required");
  for (int i = 0; i < 8; ++i)
    if (p.expected_packets.at(64)[i] != p.control.channel_map[i])
      throw std::invalid_argument("RC channel mapping differs from commissioned RX_MAP");
  const auto& ranges = p.expected_packets.at(34);
  if (ranges.size() % 4 || ranges.size() > 80)
    throw std::invalid_argument("invalid AUX mode range layout");
  bool arm_bound = false, angle_bound = false;
  for (std::size_t i = 0; i < ranges.size(); i += 4) {
    const int aux = ranges[i + 1] + 4, lo = 900 + 25 * ranges[i + 2], hi = 900 + 25 * ranges[i + 3];
    if (lo >= hi)
      continue;
    if (aux > 7 || hi > 2100)
      throw std::invalid_argument("unsupported active AUX range");
    if (ranges[i] == 0) {
      if (aux != p.control.arm_aux || p.control.arm_on < lo || p.control.arm_on >= hi ||
          (p.control.arm_off >= lo && p.control.arm_off < hi))
        throw std::invalid_argument("AUX arm values do not match mode range");
      arm_bound = true;
    } else if (ranges[i] == 1) {
      if (aux != p.control.angle_aux || p.control.angle_on < lo || p.control.angle_on >= hi)
        throw std::invalid_argument("ANGLE values do not match mode range");
      angle_bound = true;
    } else if (p.control.neutral[aux] >= lo && p.control.neutral[aux] < hi)
      throw std::invalid_argument("neutral AUX enables an uncommissioned mode");
  }
  if (!arm_bound || !angle_bound)
    throw std::invalid_argument("explicit AUX arming and ANGLE ranges required");
  const auto& boxes = p.expected_packets.at(119);
  if (boxes.size() > 32 ||
      std::set<std::uint8_t>(boxes.begin(), boxes.end()).size() != boxes.size() ||
      std::find(boxes.begin(), boxes.end(), 0) == boxes.end() ||
      std::find(boxes.begin(), boxes.end(), 1) == boxes.end() ||
      std::find(boxes.begin(), boxes.end(), 27) == boxes.end())
    throw std::invalid_argument("ARM, ANGLE and FAILSAFE status feedback required");
  if (manual) {
    const auto& receiver = p.expected_packets.at(44);
    const int midpoint = receiver[3] | (int(receiver[4]) << 8);
    const int mincheck = receiver[5] | (int(receiver[6]) << 8);
    if (p.control.idle_throttle >= mincheck || p.control.neutral[0] != midpoint ||
        p.control.neutral[1] != midpoint || p.control.neutral[2] != midpoint)
      throw std::invalid_argument(
          "manual neutral must match RX midpoint and idle throttle must be below mincheck");
    const auto& motor = p.expected_packets.at(current ? 131 : 114);
    const std::size_t offset = current ? 0 : 2;
    p.verification_throttle_limit = motor[offset] | (std::uint16_t(motor[offset + 1]) << 8);
    return p;
  }
  const auto& imu = record.at("imu");
  p.acceleration_scale = imu.at("acceleration_scale").get<Vec3>();
  p.gyro_scale = imu.at("gyro_scale").get<Vec3>();
  p.acceleration_bias = imu.at("acceleration_bias").get<Vec3>();
  p.gyro_bias = imu.at("gyro_bias").get<Vec3>();
  p.body_from_controller = imu.at("body_from_controller").get<std::array<double, 9>>();
  p.acceleration_variance = imu.at("acceleration_variance");
  p.angular_variance = imu.at("angular_variance");
  p.attitude_variance = imu.at("attitude_variance");
  p.timestamp_uncertainty = imu.at("timestamp_uncertainty_s");
  p.sample_latency = imu.at("sample_latency_s");
  if (!std::isfinite(p.sample_latency) || p.sample_latency < 0 ||
      p.sample_latency > p.control.feedback_max_age)
    throw std::invalid_argument("measured serial sample latency required");
  for (int axis = 0; axis < 3; ++axis)
    if (!std::isfinite(p.acceleration_scale[axis]) || p.acceleration_scale[axis] == 0 ||
        !std::isfinite(p.gyro_scale[axis]) || p.gyro_scale[axis] == 0 ||
        !std::isfinite(p.acceleration_bias[axis]) || !std::isfinite(p.gyro_bias[axis]))
      throw std::invalid_argument("measured IMU scales and biases required");
  for (double variance :
       {p.acceleration_variance, p.angular_variance, p.attitude_variance, p.timestamp_uncertainty})
    if (!std::isfinite(variance) || variance <= 0)
      throw std::invalid_argument("measured IMU uncertainty required");
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) {
      double product = 0;
      for (int a = 0; a < 3; ++a)
        product += p.body_from_controller[3 * i + a] * p.body_from_controller[3 * k + a];
      if (!std::isfinite(product) || std::abs(product - (i == k ? 1. : 0.)) > 1e-6)
        throw std::invalid_argument("IMU mounting matrix must be orthonormal");
    }
  const auto& r = p.body_from_controller;
  const double det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) +
                     r[2] * (r[3] * r[7] - r[4] * r[6]);
  if (std::abs(det - 1.) > 1e-6)
    throw std::invalid_argument("IMU mounting reflection rejected");
  return p;
}
}  // namespace robotics::flight
