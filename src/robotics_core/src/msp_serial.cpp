#include "robotics_core/msp_serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>

namespace robotics::msp {
SerialControl::SerialControl(std::string device, int baud, bool require_pty)
    : device_(std::move(device)), baud_(baud), require_pty_(require_pty) {
  if (device_.empty() || (baud != 115200 && baud != 57600))
    throw std::invalid_argument("serial path and supported explicit baud required");
}
SerialControl::~SerialControl() {
  close_port();
}
bool SerialControl::open_port() {
  close_port();
  fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0)
    return false;
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    close_port();
    return false;
  }
  struct stat info {};
  termios settings{};
  const char* tty = ::ttyname(fd_);
  if (require_pty_ && (!tty || std::string(tty).rfind("/dev/pts/", 0) != 0)) {
    close_port();
    return false;
  }
  if (::fstat(fd_, &info) != 0 || !S_ISCHR(info.st_mode) || ::tcgetattr(fd_, &settings) != 0) {
    close_port();
    return false;
  }
  ::cfmakeraw(&settings);
  settings.c_iflag &= ~(IXON | IXOFF | IXANY);
  const auto speed = baud_ == 115200 ? B115200 : B57600;
  ::cfsetispeed(&settings, speed);
  ::cfsetospeed(&settings, speed);
  settings.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  settings.c_cflag |= CS8 | CLOCAL | CREAD;
  settings.c_cc[VMIN] = 0;
  settings.c_cc[VTIME] = 0;
  if (::tcsetattr(fd_, TCSANOW, &settings) != 0) {
    close_port();
    return false;
  }
  parser_ = Parser{};
  begin_ = end_ = 0;
  return true;
}
void SerialControl::close_port() noexcept {
  if (fd_ >= 0)
    ::close(fd_);
  fd_ = -1;
  begin_ = end_ = 0;
}
bool SerialControl::read_only_command(std::uint8_t c) {
  switch (c) {
    case kApiVersion:
    case kFcVariant:
    case kFcVersion:
    case kBoardInfo:
    case kUid:
    case kStatus:
    case kRawImu:
    case kAttitude:
    case kRc:
    case kAnalog:
    case kBoxIds:
    case kFeature:
    case kRxMap:
    case 34:
    case 32:   // Cleanflight 2.4 battery source/configuration (read only).
    case 131:  // Cleanflight 2.4 motor bounds replacing retired MSP_MISC.
    case 44:
    case 59:
    case 75:
    case 77:
    case 111:
    case 114:
    case 125:
      return true;
    default:
      return false;
  }
}
bool SerialControl::transmit(const std::vector<std::uint8_t>& bytes) {
  if (fd_ < 0)
    return false;
  // A partial write is a transport fault. Do not append a new frame to a
  // truncated packet or wait in the control callback; the FC watchdog owns loss.
  if (::write(fd_, bytes.data(), bytes.size()) != static_cast<ssize_t>(bytes.size())) {
    close_port();
    return false;
  }
  return true;
}
bool SerialControl::query(std::uint8_t command) {
  if (!read_only_command(command))
    throw std::invalid_argument("unsupported MSP flight query");
  return transmit(encode(command));
}
bool SerialControl::write_channels(const std::array<std::uint16_t, 8>& channels) {
  return transmit(encode_rc_channels(channels));
}
std::optional<Packet> SerialControl::receive() {
  if (fd_ < 0)
    return std::nullopt;
  if (begin_ == end_) {
    pollfd event{fd_, POLLIN, 0};
    if (::poll(&event, 1, 0) < 0 || event.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      close_port();
      return std::nullopt;
    }
    const auto count = ::read(fd_, input_.data(), input_.size());
    if (count < 0 && errno != EAGAIN && errno != EINTR)
      close_port();
    if (count <= 0)
      return std::nullopt;
    begin_ = 0;
    end_ = static_cast<std::size_t>(count);
  }
  while (begin_ < end_)
    if (auto p = parser_.push(input_[begin_++]))
      return p;
  return std::nullopt;
}
SerialTelemetry::SerialTelemetry(std::string device, int baud)
    : device_(std::move(device)), baud_(baud) {
  if (device_.empty() || (baud_ != 115200 && baud_ != 57600))
    throw std::invalid_argument("serial path and supported explicit baud required");
}
SerialTelemetry::~SerialTelemetry() {
  close_port();
}
bool SerialTelemetry::open_port() {
  close_port();
  fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0)
    return false;
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    close_port();
    return false;
  }
  termios settings{};
  if (::tcgetattr(fd_, &settings) != 0) {
    close_port();
    return false;
  }
  ::cfmakeraw(&settings);
  settings.c_iflag &= ~(IXON | IXOFF | IXANY);
  const speed_t speed = baud_ == 115200 ? B115200 : B57600;
  ::cfsetispeed(&settings, speed);
  ::cfsetospeed(&settings, speed);
  settings.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  settings.c_cflag |= CS8 | CLOCAL | CREAD;
  settings.c_cc[VMIN] = 0;
  settings.c_cc[VTIME] = 0;
  if (::tcsetattr(fd_, TCSANOW, &settings) != 0) {
    close_port();
    return false;
  }
  parser_ = Parser{};
  return true;
}
void SerialTelemetry::close_port() noexcept {
  if (fd_ >= 0)
    ::close(fd_);
  fd_ = -1;
}
std::optional<Packet> SerialTelemetry::query(std::uint8_t command,
                                             std::chrono::milliseconds timeout) {
  if (command != kApiVersion && command != kFcVariant && command != kFcVersion &&
      command != kBoardInfo && command != kIdent && command != kStatus && command != kRawImu &&
      command != kRc && command != kAttitude && command != kAnalog)
    throw std::invalid_argument("MSP query is not on the read-only allowlist");
  if (timeout.count() <= 0 || timeout.count() > 1000)
    throw std::invalid_argument("serial timeout invalid");
  // Disconnection is an expected transport event, including between queries
  // in one telemetry poll. Let the owner publish unavailable data and reconnect.
  if (!connected())
    return std::nullopt;
  // MSP v1 has no transaction ID. Drop a timed-out partial reply and any
  // already queued bytes before issuing the next single outstanding query.
  parser_.discard_partial();
  if (::tcflush(fd_, TCIFLUSH) != 0) {
    close_port();
    return std::nullopt;
  }
  const auto request = encode(command);
  auto deadline = std::chrono::steady_clock::now() + timeout;
  std::size_t written = 0;
  while (written < request.size()) {
    auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                         deadline - std::chrono::steady_clock::now())
                         .count();
    if (remaining <= 0)
      return std::nullopt;
    pollfd event{fd_, POLLOUT, 0};
    const int polled = ::poll(&event, 1, static_cast<int>(remaining));
    if (polled < 0 && errno == EINTR)
      continue;
    if (polled <= 0 || (event.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      if (polled > 0)
        close_port();
      return std::nullopt;
    }
    const ssize_t n = ::write(fd_, request.data() + written, request.size() - written);
    if (n > 0)
      written += static_cast<std::size_t>(n);
    else if (n < 0 && errno != EAGAIN && errno != EINTR) {
      close_port();
      return std::nullopt;
    }
  }
  while (std::chrono::steady_clock::now() < deadline) {
    auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                         deadline - std::chrono::steady_clock::now())
                         .count();
    pollfd event{fd_, POLLIN, 0};
    const int polled = ::poll(&event, 1, static_cast<int>(remaining));
    if (polled < 0 && errno == EINTR)
      continue;
    if (polled <= 0)
      return std::nullopt;
    if (event.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      close_port();
      return std::nullopt;
    }
    std::uint8_t bytes[256];
    const ssize_t n = ::read(fd_, bytes, sizeof(bytes));
    if (n == 0) {
      close_port();
      return std::nullopt;
    }
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
      close_port();
      return std::nullopt;
    }
    for (ssize_t i = 0; i < n; ++i)
      if (auto packet = parser_.push(bytes[i]); packet && packet->command == command)
        return packet;
  }
  return std::nullopt;
}
}  // namespace robotics::msp
