#include <gtest/gtest.h>

#include "robotics_core/bspline.hpp"
#include "robotics_core/dynamics.hpp"
#include "robotics_core/ego_optimizer.hpp"
#include "robotics_core/kinodynamic_astar.hpp"

using namespace robotics::navigation;
TEST(VoxelMap, BatchEndpointsWinAndClearingRequiresEvidence) {
  VoxelMap map({0, 0, 0}, {4, 4, 4}, .25);
  const Vec3 origin{.1, .1, .1};
  map.integrate_cloud(origin, {{1.1, .1, .1}, {2.1, .1, .1}}, 3);
  EXPECT_TRUE(map.occupied({1.1, .1, .1}));
  EXPECT_TRUE(map.occupied({2.1, .1, .1}));
  map.integrate_cloud(origin, {{2.1, .1, .1}}, 3);
  EXPECT_FALSE(map.occupied({1.1, .1, .1}));
  EXPECT_TRUE(map.occupied({2.1, .1, .1}));
  EXPECT_EQ(map.at({15, 15, 15}), Occupancy::kUnknown);
}
TEST(KinodynamicAStar, PropagationAndPlan) {
  auto next = KinodynamicAStar::propagate({{0, 0, 1}, {.2, 0, 0}, 0}, {{1, 0, 0}, .5});
  EXPECT_NEAR(next.position[0], .225, 1e-12);
  EXPECT_NEAR(next.velocity[0], .7, 1e-12);
  VoxelMap map({-1, -2, 0}, {6, 2, 3}, .25, Occupancy::kFree);
  KinodynamicConfig c;
  c.max_velocity = 1;
  c.max_acceleration = 1;
  c.timeout_s = 3;
  c.max_expansions = 20000;
  auto result = KinodynamicAStar(c).plan({{0, 0, 1}, {0, 0, 0}, 0}, {3, 0, 1}, map);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_LE(norm(sub(result.states.back().position, {3, 0, 1})), c.goal_position_tolerance);
  for (const auto& s : result.states)
    EXPECT_LE(norm(s.velocity), 1 + 1e-9);
}
TEST(KinodynamicAStar, ObstacleAndFailure) {
  VoxelMap map({-1, -2, 0}, {5, 2, 3}, .25, Occupancy::kFree);
  map.fill_box({1, -.5, 0}, {2, .5, 3});
  KinodynamicConfig c;
  c.heuristic_weight = 2;
  c.timeout_s = 5;
  c.max_expansions = 40000;
  auto r = KinodynamicAStar(c).plan({{0, 0, 1}, {0, 0, 0}, 0}, {3, 0, 1}, map);
  ASSERT_TRUE(r.success) << r.message;
  for (std::size_t i = 1; i < r.states.size(); ++i)
    EXPECT_FALSE(map.segment_occupied(r.states[i - 1].position, r.states[i].position, .04));
  VoxelMap blocked({-1, -2, 0}, {5, 2, 3}, .25, Occupancy::kFree);
  blocked.fill_box({1, -2, 0}, {2, 2, 3});
  c.timeout_s = .5;
  EXPECT_FALSE(KinodynamicAStar(c).plan({{0, 0, 1}, {0, 0, 0}, 0}, {3, 0, 1}, blocked).success);
}
TEST(BSpline, AnalyticDerivativesAndValidation) {
  std::vector<Vec3> cp{{0, 0, 1}, {.8, 0, 1}, {1.6, 0, 1}, {2.4, 0, 1}, {3, 0, 1}};
  BSpline s(cp, 5, 3);
  EXPECT_EQ(s.position(0), cp.front());
  EXPECT_EQ(s.position(5), cp.back());
  double e = 1e-5;
  auto numeric = mul(sub(s.position(2 + e), s.position(2 - e)), 1 / (2 * e));
  for (int i = 0; i < 3; ++i)
    EXPECT_NEAR(s.velocity(2)[i], numeric[i], 1e-6);
  VoxelMap map({-1, -2, 0}, {6, 2, 3}, .25, Occupancy::kFree);
  EXPECT_TRUE(s.validate(map, {2, 2}, .02).valid);
}
TEST(EgoOptimizer, GradientAndOptimization) {
  VoxelMap map({-1, -2, 0}, {6, 2, 3}, .25, Occupancy::kFree);
  std::vector<Vec3> g{{0, 0, 1}, {.7, .2, 1}, {1.4, .4, 1}, {2.1, .2, 1}, {3, 0, 1}};
  EgoOptimizer opt;
  std::vector<Vec3> analytic;
  auto c = opt.objective(g, g, map, 5, {2, 2}, &analytic);
  double e = 1e-6;
  for (std::size_t i = 1; i + 1 < g.size(); ++i)
    for (int axis = 0; axis < 3; ++axis) {
      auto plus = g, minus = g;
      plus[i][axis] += e;
      minus[i][axis] -= e;
      double numeric = (opt.objective(plus, g, map, 5, {2, 2}).total() -
                        opt.objective(minus, g, map, 5, {2, 2}).total()) /
                       (2 * e);
      EXPECT_NEAR(analytic[i][axis], numeric, 2e-4);
    }
  auto r = opt.optimize(g, map, 5, {2, 2});
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_LE(r.final.total(), c.total() + 1e-9);
}
TEST(EgoOptimizer, AccelerationPenaltyGradient) {
  VoxelMap map({-1, -2, 0}, {6, 2, 3}, .25, Occupancy::kFree);
  std::vector<Vec3> guide{{0, 0, 1}, {.4, 0, 1}, {1.6, .5, 1}, {2.0, -.4, 1}, {3.0, 0, 1}};
  EgoOptimizer optimizer;
  std::vector<Vec3> gradient;
  auto cost = optimizer.objective(guide, guide, map, 3, {4, .2}, &gradient);
  ASSERT_GT(cost.feasibility, 0);
  constexpr double epsilon = 1e-6;
  for (std::size_t i = 1; i + 1 < guide.size(); ++i)
    for (int axis = 0; axis < 3; ++axis) {
      auto plus = guide, minus = guide;
      plus[i][axis] += epsilon;
      minus[i][axis] -= epsilon;
      const double numeric = (optimizer.objective(plus, guide, map, 3, {4, .2}).total() -
                              optimizer.objective(minus, guide, map, 3, {4, .2}).total()) /
                             (2 * epsilon);
      EXPECT_NEAR(gradient[i][axis], numeric, 1e-3);
    }
}
TEST(Dynamics, ClosedLoopStateEvolution) {
  DoubleIntegrator sim({{0, 0, 1}, {0, 0, 0}, 0}, {.02, 2, 2, 0, 0, 0, 0});
  for (int i = 0; i < 50; ++i)
    sim.step({1, 0, 0});
  EXPECT_NEAR(sim.ground_truth().position[0], .5, 1e-9);
  EXPECT_NEAR(sim.ground_truth().velocity[0], 1, 1e-9);
}
TEST(VoxelMap, RayIntegrationAndInflation) {
  VoxelMap map({0, 0, 0}, {4, 4, 4}, .25, Occupancy::kUnknown);
  map.integrate_ray({.1, .1, .1}, {2.1, .1, .1}, 3, true);
  EXPECT_FALSE(map.occupied({1, .1, .1}));
  EXPECT_TRUE(map.occupied({2.1, .1, .1}));
  auto inflated = map.inflated(.3);
  EXPECT_TRUE(inflated.occupied({2.1, .35, .1}));
  EXPECT_EQ(map.at({15, 15, 15}), Occupancy::kUnknown);
}

TEST(PhysicalVisibility, UnknownSpaceReservesTheVehicleEnvelope) {
  robotics::navigation::VoxelMap map({0, 0, 0}, {4, 4, 4}, .25,
                                     robotics::navigation::Occupancy::kFree);
  map.set({2, 2, 2}, robotics::navigation::Occupancy::kUnknown);
  EXPECT_FALSE(map.inflated(.5).occupied({2.25, 2, 2}));
  EXPECT_TRUE(map.inflated(.5, true).occupied({2.25, 2, 2}));
  EXPECT_FALSE(map.inflated(.5, true).occupied({1, 1, 1}));
}

TEST(PhysicalVisibility, VehicleEnvelopeCannotCrossTheFlightVolumeBoundary) {
  robotics::navigation::VoxelMap map({0, 0, 0}, {4, 4, 4}, .25,
                                     robotics::navigation::Occupancy::kFree);
  auto safe = map.inflated(.5, true);
  EXPECT_TRUE(safe.occupied({.1, 2, 2}));
  EXPECT_TRUE(safe.occupied({3.9, 2, 2}));
  EXPECT_FALSE(safe.occupied({2, 2, 2}));
}

TEST(VoxelMap, GroundContactIsExplicitAndNeverMakesGroundFreeForOrdinaryPlanning) {
  VoxelMap map({-1, -1, -.5}, {1, 1, 1}, .1);
  map.seed_verified_free({-.8, -.8, -.35}, {.8, .8, .8}, 1., 2.);
  map.seed_support_plane({-.8, -.8, -.35}, {.8, .8, .8}, -.25, 1., 2.);
  EXPECT_TRUE(map.occupied({0, 0, -.25}));
  EXPECT_TRUE(map.inflated(.32, true).occupied({0, 0, 0}));
  EXPECT_TRUE(map.ground_contact_corridor_clear({0, 0, 0}, {0, 0, .4}, .32, -.25, .025));
  EXPECT_FALSE(map.ground_contact_corridor_clear({0, 0, 0}, {.1, 0, .4}, .32, -.25, .025));
  auto unknown = map;
  unknown.set({.1, 0, .1}, Occupancy::kUnknown);
  EXPECT_FALSE(unknown.ground_contact_corridor_clear({0, 0, 0}, {0, 0, .4}, .32, -.25, .025));
  auto obstacle = map;
  obstacle.set({.1, 0, .1}, Occupancy::kOccupied);
  EXPECT_FALSE(obstacle.ground_contact_corridor_clear({0, 0, 0}, {0, 0, .4}, .32, -.25, .025));
  obstacle.set({.1, 0, .1},
               Occupancy::kGround);  // A label away from the support plane cannot bypass collision.
  EXPECT_FALSE(obstacle.ground_contact_corridor_clear({0, 0, 0}, {0, 0, .4}, .32, -.25, .025));
  map.expire_observations(3.01, .2);
  EXPECT_FALSE(map.ground_contact_corridor_clear({0, 0, 0}, {0, 0, .4}, .32, -.25, .025));
}
TEST(VoxelMap, NonGroundObstacleEndpointsWinInsideTheSameSupportVoxel) {
  VoxelMap map({-1, -1, -.5}, {1, 1, 1}, .1, Occupancy::kFree);
  map.integrate_cloud({0, 0, .2}, {{.2, 0, -.25}, {.2, 0, -.22}}, 1., 1., {1, 0});
  map.seed_support_plane({-.8, -.8, -.35}, {.8, .8, .8}, -.25, 1., 2.);
  VoxelMap::Index index{};
  ASSERT_TRUE(map.world_to_index({.2, 0, -.25}, index));
  EXPECT_EQ(map.at(index), Occupancy::kOccupied);
  EXPECT_FALSE(map.ground_contact_corridor_clear({0, 0, 0}, {0, 0, .4}, .32, -.25, .025));
  EXPECT_THROW(map.integrate_cloud({0, 0, .2}, {{.2, 0, -.25}}, 1., 1., {1, 0}),
               std::invalid_argument);
  EXPECT_THROW(map.seed_support_plane({-.8, -.8, 0}, {.8, .8, .8}, -.25, 1., 2.),
               std::invalid_argument);
  EXPECT_THROW(map.seed_support_plane({-.8, -.8, -.35}, {.8, .8, .8}, -.25, 1., 31.),
               std::invalid_argument);
}
