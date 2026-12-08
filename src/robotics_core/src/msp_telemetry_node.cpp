#include <sys/stat.h>
#include <tf2/LinearMath/Quaternion.h>
#include <unistd.h>

#include <chrono>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "flight_interfaces/msg/flight_controller_status.hpp"
#include "flight_interfaces/msg/msp_controller_identity.hpp"
#include "flight_interfaces/msg/msp_raw_telemetry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robotics_core/msp_serial.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;
class MspTelemetryNode final : public rclcpp::Node {
 public:
  MspTelemetryNode() : Node("msp_telemetry") {
    enabled_ = declare_parameter("transport_enabled", false);
    const auto device = declare_parameter("serial_device", "");
    const auto baud = declare_parameter("baud_rate", 115200);
    const auto protocol = declare_parameter("protocol", "unverified");
    const auto timestamp_policy = declare_parameter("timestamp_policy", "ros_poll_completion");
    if (timestamp_policy != "ros_poll_completion")
      throw std::invalid_argument("unsupported MSP timestamp policy");
    if (declare_parameter("hardware_output_enabled", false))
      throw std::invalid_argument("MSP telemetry node has no actuator output path");
    if (enabled_) {
      struct stat info {};
      const auto separator = device.find_last_of('/');
      const auto directory = device.substr(0, separator);
      const auto name = separator == std::string::npos ? "" : device.substr(separator + 1);
      if ((protocol != "legacy_msp_v1_candidate" && protocol != "msp_v1_read_only_candidate") ||
          name.empty() || name == "." || name == ".." ||
          device.find("UNCONFIGURED") != std::string::npos ||
          device.find_first_of(",\r\n") != std::string::npos ||
          device.find('\0') != std::string::npos ||
          (directory != "/dev/serial/by-id" && directory != "/dev/serial/by-path") ||
          ::stat(device.c_str(), &info) != 0 || !S_ISCHR(info.st_mode) ||
          ::access(device.c_str(), R_OK | W_OK) != 0)
        throw std::invalid_argument(
            "read-only MSP requires an explicit candidate protocol and accessible persistent "
            "serial character device");
      serial_ = std::make_unique<robotics::msp::SerialTelemetry>(device, baud);
    }
    status_ = create_publisher<flight_interfaces::msg::FlightControllerStatus>(
        "flight_controller/status", 10);
    raw_ = create_publisher<flight_interfaces::msg::MspRawTelemetry>(
        "flight_controller/raw_telemetry", 10);
    identity_pub_ = create_publisher<flight_interfaces::msg::MspControllerIdentity>(
        "flight_controller/identity", rclcpp::QoS(1).transient_local().reliable());
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    attitude_pub_ = create_publisher<sensor_msgs::msg::Imu>("diagnostics/imu",
                                                            rclcpp::SensorDataQoS().keep_last(2));
    timer_ = create_wall_timer(100ms, [this] { tick(); });
  }

 private:
  void probe_identity() {
    identity_ = flight_interfaces::msg::MspControllerIdentity{};
    const auto packet = serial_->query(robotics::msp::kApiVersion, 100ms);
    const auto api = packet ? robotics::msp::decode_api_version(*packet) : std::nullopt;
    if (api) {
      identity_.api_available = true;
      identity_.protocol_version = api->protocol;
      identity_.api_major = api->major;
      identity_.api_minor = api->minor;
      ++valid_packets_;
      // Only the known major-version inventory layout is inspected. Unknown
      // versions receive no further queries or guesses about flight semantics.
      if (api->major == 1 && api->protocol == 0) {
        const auto variant = serial_->query(robotics::msp::kFcVariant, 100ms);
        const auto name = variant ? robotics::msp::decode_ascii_prefix(
                                        *variant, robotics::msp::kFcVariant, 4, true)
                                  : std::nullopt;
        if (name)
          identity_.firmware_variant = *name;
        const auto version = serial_->query(robotics::msp::kFcVersion, 100ms);
        if (version && !version->error && version->payload.size() >= 3)
          identity_.firmware_version_raw = version->payload;
        const auto board = serial_->query(robotics::msp::kBoardInfo, 100ms);
        const auto id =
            board ? robotics::msp::decode_ascii_prefix(*board, robotics::msp::kBoardInfo, 4, false)
                  : std::nullopt;
        if (board && !board->error)
          identity_.board_info_raw = board->payload;
        if (id)
          identity_.board_identifier = *id;
        identity_.detail =
            "MSP v1 framing; API inventory received; control/landing/armed-mode semantics "
            "UNVERIFIED";
      } else {
        identity_.detail =
            "unsupported API major/protocol byte; further telemetry queries inhibited";
      }
    } else {
      identity_.detail =
          "API_VERSION unavailable; legacy IDENT fallback; exact firmware remains UNVERIFIED";
    }
    identity_.stamp = now();
    identity_pub_->publish(identity_);
  }
  void tick() {
    flight_interfaces::msg::MspRawTelemetry raw;
    raw.poll_started = now();
    const auto poll_begin = std::chrono::steady_clock::now();
    raw.imu_metadata =
        "raw counts; axes/scale/covariance/controller acquisition clock UNVERIFIED; no SI fusion";
    std::string detail = "transport disabled; no serial device opened";
    if (serial_) {
      const bool was_connected = serial_->connected();
      if (!was_connected && !serial_->open_port()) {
        detail = "serial unavailable; reconnect pending";
      } else {
        if (!was_connected)
          probe_identity();
        const bool modern =
            identity_.api_available && identity_.api_major == 1 && identity_.protocol_version == 0;
        const auto ident_packet =
            identity_.api_available ? std::nullopt : serial_->query(robotics::msp::kIdent, 100ms);
        const auto ident = ident_packet ? robotics::msp::decode_ident(*ident_packet) : std::nullopt;
        if (ident || modern) {
          if (ident) {
            raw.ident_available = true;
            raw.firmware_version = ident->firmware_version;
            raw.vehicle_type = ident->vehicle_type;
            raw.msp_version = ident->msp_version;
            raw.capability = ident->capability;
            ++valid_packets_;
          }
          detail =
              "candidate MSP v1 IDENT received; firmware identity and physical control remain "
              "unverified";
          if (modern)
            detail = identity_.detail;
          const auto status_packet = serial_->query(robotics::msp::kStatus, 100ms);
          if (status_packet && !status_packet->error)
            raw.status_payload = status_packet->payload;
          const auto status =
              status_packet
                  ? robotics::msp::decode_status(
                        *status_packet,
                        identity_.api_minor == 39 && identity_.firmware_variant == "CLFL" &&
                            identity_.firmware_version_raw == std::vector<std::uint8_t>({2, 4, 1}))
                  : std::nullopt;
          if (status) {
            raw.status_available = true;
            raw.cycle_time_us = status->cycle_time_us;
            raw.i2c_errors = status->i2c_errors;
            raw.sensor_flags = status->sensor_flags;
            raw.mode_flags = status->mode_flags;
            raw.profile = status->profile;
            ++valid_packets_;
          }
          const auto analog_packet = serial_->query(robotics::msp::kAnalog, 100ms);
          if (analog_packet && !analog_packet->error)
            raw.analog_payload = analog_packet->payload;
          const auto analog =
              analog_packet ? robotics::msp::decode_analog(*analog_packet) : std::nullopt;
          if (analog) {
            raw.analog_available = true;
            raw.battery_raw = analog->battery_raw;
            raw.power_meter_raw = analog->power_meter;
            raw.rssi_raw = analog->rssi;
            raw.current_raw = analog->current_raw;
            ++valid_packets_;
          }
          const auto imu = serial_->query(robotics::msp::kRawImu, 100ms);
          if (imu && !imu->error && imu->payload.size() == 18) {
            raw.raw_imu_available = true;
            for (std::size_t i = 0; i < 9; ++i) {
              const int bits = int(imu->payload[2 * i]) | (int(imu->payload[2 * i + 1]) << 8);
              raw.raw_imu[i] = static_cast<std::int16_t>(bits < 32768 ? bits : bits - 65536);
            }
            ++valid_packets_;
          }
          const bool attitude_supported =
              identity_.firmware_variant == "CLFL" &&
              ((identity_.api_minor == 39 &&
                identity_.firmware_version_raw == std::vector<std::uint8_t>({2, 4, 1})) ||
               (identity_.api_minor == 19 &&
                identity_.firmware_version_raw == std::vector<std::uint8_t>({1, 13, 0})));
          const auto attitude_packet =
              attitude_supported ? serial_->query(robotics::msp::kAttitude, 100ms) : std::nullopt;
          const auto attitude =
              attitude_packet ? robotics::msp::decode_attitude(*attitude_packet) : std::nullopt;
          if (attitude) {
            sensor_msgs::msg::Imu m;
            m.header.stamp = now();  // host poll receipt, not exposure or controller sample time
            m.header.frame_id = "base_link";
            tf2::Quaternion q;
            q.setRPY(attitude->radians[0], -attitude->radians[1], -attitude->radians[2]);
            m.orientation.x = q.x();
            m.orientation.y = q.y();
            m.orientation.z = q.z();
            m.orientation.w = q.w();
            m.orientation_covariance[0] = m.orientation_covariance[4] =
                m.orientation_covariance[8] = .01;
            m.angular_velocity_covariance[0] = m.linear_acceleration_covariance[0] = -1;
            attitude_pub_->publish(m);
          }
          if (modern && raw.status_payload.empty()) {
            if (++missed_status_ >= 3) {
              serial_->close_port();
              missed_status_ = 0;
            }
          } else {
            missed_status_ = 0;
          }
        } else if (identity_.api_available) {
          detail = identity_.detail;
        } else {
          detail =
              ident_packet && ident_packet->error
                  ? "controller explicitly rejected MSP v1 IDENT; check firmware and port protocol"
                  : "MSP IDENT unavailable or malformed; check baud, wiring and firmware protocol";
          if (++missed_ident_ >= 3) {
            serial_->close_port();
            missed_ident_ = 0;
          }
        }
        if (ident || modern)
          missed_ident_ = 0;
        if (!serial_->connected())
          detail = "serial disconnected during poll; reconnect pending";
      }
    }
    // This aggregate is stamped at host poll completion, never as controller
    // sensor acquisition time. Individual replies may span several queries.
    raw.stamp = now();
    raw.poll_duration_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - poll_begin).count();
    raw_->publish(raw);
    flight_interfaces::msg::FlightControllerStatus status;
    status.stamp = raw.stamp;
    status.connected =
        (raw.ident_available || !raw.status_payload.empty()) && serial_ && serial_->connected();
    status.hardware_output_enabled = false;
    status.command_gate_open = false;
    status.valid_packets = valid_packets_;
    status.invalid_packets = serial_ ? serial_->invalid_packets() : 0;
    status.command_rate_hz = 0;
    status.detail = detail;
    status_->publish(status);
    diagnostic_msgs::msg::DiagnosticArray diagnostics;
    diagnostics.header.stamp = raw.stamp;
    diagnostic_msgs::msg::DiagnosticStatus d;
    d.name = "msp_read_only_telemetry";
    d.hardware_id = "unverified-flight-controller";
    d.level = status.connected ? diagnostic_msgs::msg::DiagnosticStatus::WARN
                               : diagnostic_msgs::msg::DiagnosticStatus::STALE;
    d.message = detail;
    diagnostics.status.push_back(d);
    diagnostics_->publish(diagnostics);
  }
  bool enabled_{};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr attitude_pub_;
  std::uint32_t valid_packets_{}, missed_ident_{}, missed_status_{};
  std::unique_ptr<robotics::msp::SerialTelemetry> serial_;
  flight_interfaces::msg::MspControllerIdentity identity_;
  rclcpp::Publisher<flight_interfaces::msg::MspControllerIdentity>::SharedPtr identity_pub_;
  rclcpp::Publisher<flight_interfaces::msg::FlightControllerStatus>::SharedPtr status_;
  rclcpp::Publisher<flight_interfaces::msg::MspRawTelemetry>::SharedPtr raw_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<MspTelemetryNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("msp_telemetry"), "%s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}
