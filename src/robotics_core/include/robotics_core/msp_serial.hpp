#pragma once
#include <array>
#include <chrono>
#include <optional>
#include <string>

#include "robotics_core/msp.hpp"

namespace robotics::msp {
// Nonblocking production link. The flight adapter is its sole owner; diagnostics
// continue to use the read-only SerialTelemetry interface below.
class SerialControl {
 public:
  SerialControl(std::string device, int baud, bool require_pty = false);
  ~SerialControl();
  SerialControl(const SerialControl&) = delete;
  SerialControl& operator=(const SerialControl&) = delete;
  bool open_port();
  void close_port() noexcept;
  bool connected() const noexcept {
    return fd_ >= 0;
  }
  bool query(std::uint8_t command);
  bool write_channels(const std::array<std::uint16_t, 8>& channels);
  std::optional<Packet> receive();
  static bool read_only_command(std::uint8_t);

 private:
  bool transmit(const std::vector<std::uint8_t>&);
  std::string device_;
  int baud_, fd_{-1};
  bool require_pty_{};
  Parser parser_;
  std::array<std::uint8_t, 512> input_{};
  std::size_t begin_{}, end_{};
};
// Read-only MSP v1 transport. Only legacy archive query IDs are accepted.
class SerialTelemetry {
 public:
  SerialTelemetry(std::string device, int baud);
  ~SerialTelemetry();
  SerialTelemetry(const SerialTelemetry&) = delete;
  SerialTelemetry& operator=(const SerialTelemetry&) = delete;
  bool open_port();
  void close_port() noexcept;
  bool connected() const noexcept {
    return fd_ >= 0;
  }
  // Disconnection/timeouts return nullopt; unsupported commands or invalid timeouts throw.
  std::optional<Packet> query(std::uint8_t command, std::chrono::milliseconds timeout);
  std::size_t invalid_packets() const noexcept {
    return parser_.invalid_packets();
  }

 private:
  std::string device_;
  int baud_;
  int fd_{-1};
  Parser parser_;
};
}  // namespace robotics::msp
