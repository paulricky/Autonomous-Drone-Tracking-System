#pragma once
#include <algorithm>
#include <cmath>

#include "robotics_core/bspline.hpp"

namespace robotics::navigation {
inline double observable_speed_limit(double free_distance, double reserve, double latency,
                                     double braking_acceleration) {
  if (!std::isfinite(free_distance) || !std::isfinite(reserve) || !std::isfinite(latency) ||
      !std::isfinite(braking_acceleration) || free_distance <= reserve || reserve < 0 ||
      latency < 0 || braking_acceleration <= 0)
    return 0;
  const double delay = braking_acceleration * latency;
  return std::max(
      0., std::sqrt(delay * delay + 2 * braking_acceleration * (free_distance - reserve)) - delay);
}
inline bool forward_curve(const BSpline& curve, double yaw, double tolerance, double max_jerk,
                          double dt = .02) {
  if (!std::isfinite(yaw) || tolerance <= 0 || max_jerk <= 0 || dt <= 0)
    return false;
  const Vec3 forward{std::cos(yaw), std::sin(yaw), 0}, left{-forward[1], forward[0], 0};
  for (const auto& s : curve.sample(dt)) {
    const double horizontal = std::hypot(s.velocity[0], s.velocity[1]);
    if (dot(s.velocity, forward) < -1e-7 ||
        std::abs(dot(s.velocity, left)) > std::max(1e-7, horizontal * std::sin(tolerance)) ||
        norm(s.jerk) > max_jerk)
      return false;
  }
  return true;
}
}  // namespace robotics::navigation
