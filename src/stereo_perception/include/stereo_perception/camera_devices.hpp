#pragma once

#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>
#include <string>
#include <system_error>

namespace robotics::perception {
inline void validate_camera_identity(const std::string& path) {
  const auto separator = path.find_last_of('/');
  const auto directory = path.substr(0, separator);
  const auto name = separator == std::string::npos ? "" : path.substr(separator + 1);
  if ((directory != "/dev/v4l/by-id" && directory != "/dev/v4l/by-path") || name.empty() ||
      name == "." || name == ".." || path.find("UNCONFIGURED") != std::string::npos ||
      path.find_first_of(",\r\n") != std::string::npos || path.find('\0') != std::string::npos)
    throw std::invalid_argument("invalid persistent camera identity: " + path);
}

inline dev_t character_device_identity(const std::string& path) {
  struct stat info {};
  if (::stat(path.c_str(), &info) != 0)
    throw std::system_error(errno, std::generic_category(), "cannot stat device " + path);
  if (!S_ISCHR(info.st_mode))
    throw std::invalid_argument("not a character device: " + path);
  if (::access(path.c_str(), R_OK | W_OK) != 0)
    throw std::system_error(errno, std::generic_category(), "device inaccessible " + path);
  return info.st_rdev;
}

inline void validate_distinct_character_devices(const std::string& left, const std::string& right) {
  const auto left_device = character_device_identity(left);
  const auto right_device = character_device_identity(right);
  // Device nodes/bind mounts can have different inode/path identities while
  // referring to the same hardware. filesystem::equivalent is unsuitable here.
  if (left_device == right_device)
    throw std::invalid_argument("left and right camera paths refer to the same character device");
}

inline void validate_camera_devices(const std::string& left, const std::string& right) {
  validate_camera_identity(left);
  validate_camera_identity(right);
  validate_distinct_character_devices(left, right);
}
}  // namespace robotics::perception
