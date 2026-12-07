#include <gtest/gtest.h>

#include "robotics_core/forward_motion.hpp"
#include "robotics_core/kinodynamic_astar.hpp"

using namespace robotics::navigation;
TEST(ForwardMotion, PlannerRotatesAtRestBeforeTranslatingInNewHeading) {
  VoxelMap map({-2, -2, 0}, {3, 3, 2}, .25, Occupancy::kFree);
  KinodynamicConfig c;
  c.forward_only = true;
  c.max_yaw_rate = 3.141592653589793;
  c.heading_resolution = 3.141592653589793 / 2;
  c.max_velocity = .5;
  c.max_acceleration = .5;
  c.velocity_resolution = .25;
  c.timeout_s = 3;
  c.max_expansions = 30000;
  auto result = KinodynamicAStar(c).plan({{0, 0, 1}, {}, 0, 0, 0}, {0, 1, 1}, map);
  ASSERT_TRUE(result.success) << result.message;
  bool rotated = false, moved = false;
  for (const auto& state : result.states) {
    if (std::abs(state.yaw_rate) > 0) {
      rotated = true;
      EXPECT_LE(norm(state.velocity), c.stop_speed);
    }
    const Vec3 forward{std::cos(state.yaw), std::sin(state.yaw), 0};
    EXPECT_GE(dot(state.velocity, forward), -1e-9);
    if (norm(state.velocity) > .1) {
      moved = true;
      EXPECT_TRUE(rotated);
    }
  }
  EXPECT_TRUE(moved);
}
TEST(ForwardMotion, CurvesRejectIntentionalLateralReverseAndExcessiveJerk) {
  BSpline forward({{0, 0, 1}, {.2, 0, 1}, {.4, 0, 1}, {.6, 0, 1}}, 5);
  EXPECT_TRUE(forward_curve(forward, 0, .1, 1));
  EXPECT_FALSE(forward_curve(forward, 3.141592653589793, .1, 1));
  EXPECT_FALSE(forward_curve(forward, 1.5707963267948966, .1, 1));
  BSpline violent({{0, 0, 1}, {.2, 0, 1}, {.4, 0, 1}, {.6, 0, 1}, {1.1, 0, 1}}, .1);
  EXPECT_FALSE(forward_curve(violent, 0, .1, 1));
}
TEST(ForwardMotion, UnknownYawEnvelopeAndLatencyBrakingAreConservative) {
  VoxelMap map({-1, -1, 0}, {2, 2, 2}, .1, Occupancy::kFree);
  map.set({.2, .2, 1}, Occupancy::kUnknown);
  EXPECT_TRUE(map.inflated(.05, true).occupied({.15, .15, 1}));
  const double speed = observable_speed_limit(.5, .2, .1, 1.);
  EXPECT_LE(speed * .1 + speed * speed / 2 + .2, .5 + 1e-10);
  EXPECT_EQ(observable_speed_limit(.1, .2, .1, 1.), 0);
}
TEST(ForwardMotion, ExpiredEvidenceNeverBecomesFreeAndNewObstaclesOverrideCommissionedSpace) {
  VoxelMap map({0, 0, 0}, {2, 2, 2}, .1);
  map.seed_verified_free({.1, .1, .1}, {1.9, 1.9, 1.9}, 1, 2);
  EXPECT_FALSE(map.occupied({1, 1, 1}));
  map.integrate_cloud({.5, .5, .5}, {{1, 1, 1}}, 2, 1.1);
  EXPECT_TRUE(map.occupied({1, 1, 1}));
  map.expire_observations(1.5, .2);
  EXPECT_TRUE(map.occupied({1, 1, 1}));
  EXPECT_FALSE(map.occupied({1.5, 1.5, 1.5}));
  map.expire_observations(3.1, .2);
  EXPECT_TRUE(map.occupied({1.5, 1.5, 1.5}));
}
