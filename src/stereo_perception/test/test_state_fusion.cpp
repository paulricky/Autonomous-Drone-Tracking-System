#include <gtest/gtest.h>

#include "stereo_perception/state_estimator.hpp"

using namespace robotics::perception;
class FusionTest : public testing::Test {
 protected:
  StateEstimator estimator{camera_pose({0, 0, 0})};
  FusionConfig config;
  OdometryResult visual;
  double time = 1;
  InertialSample input;
  void SetUp() override {
    config.body_from_camera = camera_pose({0, 0, 0});
    config.visual_position_variance = .0004;
    config.visual_attitude_variance = .01;
    config.bias_walk_variance = config.gyro_bias_walk_variance = .00001;
    config.max_position_variance = .1;
    config.max_visual_age = .2;
    config.max_imu_gap = .05;
    config.stationary_acceleration_error = .1;
    config.stationary_rate = .03;
    config.timestamp_uncertainty = .005;
    config.range_variance = .0001;
    config.range_ground_distance = .25;
    config.stationary_samples = 20;
    estimator.configure_fusion(config);
    visual.valid = true;
    visual.inliers = 100;
    visual.reprojection_error = .1;
    visual.previous_to_current = cv::Matx44d::eye();
    estimator.update(visual, time);
    input.specific_force = {.03, -.02, 9.81665};
    input.acceleration_variance = input.angular_variance = input.attitude_variance = .0001;
  }
  void initialize() {
    for (int i = 1; i <= 80; ++i) {
      time = 1 + i * .01;
      if (i % 10 == 0)
        estimator.update(visual, time);
      input.stamp = time;
      estimator.inertial(input);
    }
  }
};
TEST_F(FusionTest, StationaryGravityBiasCovarianceAndNoPrivilegedInput) {
  initialize();
  auto state = estimator.fused(time);
  ASSERT_TRUE(state.initialized);
  ASSERT_TRUE(state.healthy);
  EXPECT_NEAR(state.bias[0], .03, 1e-8);
  EXPECT_NEAR(state.bias[1], -.02, 1e-8);
  EXPECT_NEAR(state.bias[2], .01, 1e-8);
  EXPECT_LT(cv::norm(state.velocity), 1e-7);
  for (int i = 0; i < 9; ++i)
    EXPECT_GT(state.covariance(i, i), 0);
  EXPECT_LT(cv::norm(state.covariance - state.covariance.t()), 1e-10);
}
TEST_F(FusionTest, StereoImuInitializationHasNoRangeSensorPrerequisite) {
  config.range_variance = config.range_ground_distance = 0;
  estimator.configure_fusion(config);
  estimator.update(visual, time);
  initialize();
  EXPECT_TRUE(estimator.fused(time).healthy);
  EXPECT_FALSE(estimator.range(.25, time, .0001));
  config.range_ground_distance = .25;
  EXPECT_THROW(estimator.configure_fusion(config), std::invalid_argument);
}
TEST_F(FusionTest, MovingInitializationAndInvalidCovarianceAreRejected) {
  input.stamp = 1.01;
  input.angular_velocity = {0, 0, .2};
  EXPECT_FALSE(estimator.inertial(input));
  EXPECT_FALSE(estimator.fused(1.01).initialized);
  input.angular_velocity = {};
  input.stamp = 1.02;
  input.acceleration_variance = -1;
  EXPECT_FALSE(estimator.inertial(input));
}
TEST_F(FusionTest, StaleVisualInputAndImuLossInvalidateWithoutAutomaticReset) {
  initialize();
  ASSERT_TRUE(estimator.fused(time).healthy);
  for (int i = 0; i < 30; ++i) {
    time += .01;
    input.stamp = time;
    estimator.inertial(input);
  }
  EXPECT_FALSE(estimator.fused(time).healthy);
  time += .1;
  input.stamp = time;
  EXPECT_FALSE(estimator.inertial(input));
  EXPECT_FALSE(estimator.fused(time).healthy);
  EXPECT_FALSE(estimator.inertial(input));
}
TEST_F(FusionTest, DelayedVisualCorrectionReplaysBoundedImuHistoryAndRange) {
  initialize();
  for (int i = 0; i < 4; ++i) {
    time += .01;
    input.stamp = time;
    estimator.inertial(input);
  }
  ASSERT_TRUE(estimator.range(.252, time, .0001));
  const double before = estimator.fused(time).world_from_body(2, 3);
  // A late image corrects an earlier state and the later range update is replayed.
  estimator.update(visual, time - .02);
  auto state = estimator.fused(time);
  EXPECT_TRUE(state.healthy);
  EXPECT_GT(before, 0);
  EXPECT_GT(state.world_from_body(2, 3), 0);
  EXPECT_FALSE(estimator.range(.05, time + .001, .0001));
  EXPECT_FALSE(estimator.range(.9, time + .001, .0001));
  EXPECT_FALSE(estimator.range(.25, time - .01, .0001));
}
TEST(StereoCalibrationPhysical, BaselineIsAConstraintNotAnIntrinsicSubstitute) {
  SyntheticConfig config;
  config.baseline = .055;
  auto calibration = SyntheticStereo(config).calibration();
  EXPECT_NO_THROW(calibration.require_baseline(.055, .001));
  EXPECT_THROW(calibration.require_baseline(.1, .001), std::invalid_argument);
  EXPECT_THROW(calibration.require_baseline(.055, 0), std::invalid_argument);
}
