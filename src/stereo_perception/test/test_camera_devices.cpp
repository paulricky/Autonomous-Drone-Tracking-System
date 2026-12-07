#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "stereo_perception/camera_devices.hpp"

using namespace robotics::perception;

TEST(CameraDevices, PersistentNamesAllowColonsButRejectInvalidIdentities) {
  EXPECT_NO_THROW(validate_camera_identity("/dev/v4l/by-path/platform-usb-0:1.0-video-index0"));
  EXPECT_NO_THROW(validate_camera_identity("/dev/v4l/by-id/usb-left-video-index0"));
  for (const auto& path :
       {"/dev/video0", "/dev/video2", "", "/dev/v4l/by-id/", "/dev/v4l/by-id/../video0",
        "/dev/v4l/by-id/UNCONFIGURED", "/dev/v4l/by-id/a,b", "/dev/v4l/by-path/a\nb"})
    EXPECT_THROW(validate_camera_identity(path), std::invalid_argument) << path;
}

TEST(CameraDevices, DistinctCharacterDevicesAndDuplicateAliases) {
  // Kernel character devices only; no camera/controller is opened.
  EXPECT_NO_THROW(validate_distinct_character_devices("/dev/null", "/dev/zero"));
  EXPECT_THROW(validate_distinct_character_devices("/dev/null", "/dev/null"),
               std::invalid_argument);
  char directory[] = "/tmp/camera-devices-XXXXXX";
  ASSERT_NE(::mkdtemp(directory), nullptr);
  const std::filesystem::path root(directory);
  std::filesystem::create_symlink("/dev/null", root / "left:0");
  std::filesystem::create_symlink("/dev/null", root / "right:0");
  EXPECT_THROW(
      validate_distinct_character_devices((root / "left:0").string(), (root / "right:0").string()),
      std::invalid_argument);
  std::filesystem::remove(root / "right:0");
  std::filesystem::create_symlink("/dev/zero", root / "right:0");
  EXPECT_NO_THROW(
      validate_distinct_character_devices((root / "left:0").string(), (root / "right:0").string()));
  EXPECT_THROW(character_device_identity((root / "missing").string()), std::system_error);
  std::filesystem::create_symlink(root / "missing", root / "dangling");
  EXPECT_THROW(character_device_identity((root / "dangling").string()), std::system_error);
  EXPECT_THROW(character_device_identity(root.string()), std::invalid_argument);
  std::ofstream(root / "regular") << "not a camera";
  EXPECT_THROW(character_device_identity((root / "regular").string()), std::invalid_argument);
  if (::geteuid() != 0) {
    std::filesystem::permissions(root, std::filesystem::perms::none);
    EXPECT_THROW(character_device_identity((root / "left:0").string()), std::system_error);
    std::filesystem::permissions(root, std::filesystem::perms::owner_all);
  }
  std::filesystem::remove_all(root);
}

#ifdef __linux__
TEST(CameraDevices, DeviceNumbersMatchAcrossDifferentInodes) {
  if (::geteuid() != 0)
    GTEST_SKIP() << "requires Linux CAP_MKNOD; nodes are never opened";
  char directory[] = "/tmp/camera-device-numbers-XXXXXX";
  ASSERT_NE(::mkdtemp(directory), nullptr);
  const std::filesystem::path root(directory);
  const auto left = (root / "left").string();
  const auto right = (root / "right").string();
  const auto duplicate = (root / "duplicate").string();
  // Reuse device numbers already allowed by Docker's device policy. Invented
  // V4L2 numbers are intentionally inaccessible without mapping real hardware.
  struct stat null_info {
  }, zero_info{};
  ASSERT_EQ(::stat("/dev/null", &null_info), 0);
  ASSERT_EQ(::stat("/dev/zero", &zero_info), 0);
  ASSERT_NE(null_info.st_rdev, zero_info.st_rdev);
  if (::mknod(left.c_str(), S_IFCHR | 0600, null_info.st_rdev) != 0) {
    std::filesystem::remove_all(root);
    GTEST_SKIP() << "CAP_MKNOD unavailable";
  }
  ASSERT_EQ(::mknod(right.c_str(), S_IFCHR | 0600, zero_info.st_rdev), 0);
  ASSERT_EQ(::mknod(duplicate.c_str(), S_IFCHR | 0600, null_info.st_rdev), 0);
  struct stat left_info {
  }, duplicate_info{};
  ASSERT_EQ(::stat(left.c_str(), &left_info), 0);
  ASSERT_EQ(::stat(duplicate.c_str(), &duplicate_info), 0);
  ASSERT_NE(left_info.st_ino, duplicate_info.st_ino);
  EXPECT_NO_THROW(validate_distinct_character_devices(left, right));
  EXPECT_THROW(validate_distinct_character_devices(left, duplicate), std::invalid_argument);
  std::filesystem::remove_all(root);
}
#endif
