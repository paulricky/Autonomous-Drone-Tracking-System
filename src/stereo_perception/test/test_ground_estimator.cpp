#include <gtest/gtest.h>

#include <limits>

#include "stereo_perception/ground_estimator.hpp"
#include "stereo_perception/stereo_pipeline.hpp"

using namespace robotics::perception;
namespace {
cv::Mat ground_depth(double height) {
  cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  for (int y = 241; y < depth.rows; ++y)
    for (int x = 0; x < depth.cols; ++x)
      depth.at<float>(y, x) = height * 552 / (y - 240);
  return depth;
}
cv::Mat projection() {
  return (cv::Mat_<double>(3, 4) << 552, 0, 320, 0, 0, 552, 240, 0, 0, 0, 1, 0);
}
}  // namespace
TEST(StereoGround, OpticalToFluAndBodyOriginClearanceAreAppliedOnce) {
  GroundEstimator estimator;
  const auto mount = camera_pose({.052, .030, .035});
  auto result = estimator.estimate(ground_depth(.20), projection(), mount, {0, 0, 1}, 30.63, .02);
  ASSERT_TRUE(result.valid) << result.detail;
  EXPECT_NEAR(result.distance, .165, .001);  // camera is 35 mm above body origin
  EXPECT_NEAR(result.normal[2], 1, .001);
  EXPECT_GE(result.inlier_fraction, .99);
  EXPECT_GT(result.variance, .0036);
}
TEST(StereoGround, MissingDepthWallAndWrongGravityNeverCreateGround) {
  GroundEstimator estimator;
  cv::Mat invalid(480, 640, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  EXPECT_FALSE(
      estimator.estimate(invalid, projection(), camera_pose({}), {0, 0, 1}, 30.63, .02).valid);
  cv::Mat wall(480, 640, CV_32FC1, cv::Scalar(1.5));
  EXPECT_FALSE(
      estimator.estimate(wall, projection(), camera_pose({}), {0, 0, 1}, 30.63, .02).valid);
  EXPECT_FALSE(
      estimator.estimate(ground_depth(.2), projection(), camera_pose({}), {0, 1, 0}, 30.63, .02)
          .valid);
}
TEST(StereoGround, BodyTiltUsesImuGravityAndUncertaintyDoesNotClaimExposureSync) {
  GroundEstimator estimator;
  cv::Matx33d rotation;
  cv::Rodrigues(cv::Vec3d(.2, -.1, 0), rotation);
  auto mount = camera_pose({});
  cv::Matx44d tilt = cv::Matx44d::eye();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      tilt(i, j) = rotation(i, j);
  auto up = rotation * cv::Vec3d(0, 0, 1);
  const auto a = estimator.estimate(ground_depth(.2), projection(), tilt * mount, up, 30.63, .02);
  const auto b = estimator.estimate(ground_depth(.2), projection(), tilt * mount, up, 30.63, .04);
  ASSERT_TRUE(a.valid);
  ASSERT_TRUE(b.valid);
  EXPECT_NEAR(a.distance, .2, .001);
  EXPECT_GT(b.variance, a.variance);
}
