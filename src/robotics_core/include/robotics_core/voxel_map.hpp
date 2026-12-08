#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "robotics_core/navigation_types.hpp"

namespace robotics::navigation {
enum class Occupancy : std::uint8_t { kUnknown = 0, kFree = 1, kOccupied = 2, kGround = 3 };
class VoxelMap {
 public:
  using Index = std::array<std::size_t, 3>;
  VoxelMap(Vec3 minimum, Vec3 maximum, double resolution, Occupancy initial = Occupancy::kUnknown);
  bool contains(const Vec3& point) const noexcept;
  bool occupied(const Vec3& point, bool unknown_is_occupied = true) const noexcept;
  void set(const Vec3& point, Occupancy value);
  void fill_box(const Vec3& lower, const Vec3& upper, Occupancy value = Occupancy::kOccupied);
  void fill(Occupancy value) noexcept;
  bool world_to_index(const Vec3&, Index&) const noexcept;
  Vec3 index_center(const Index&) const;
  Occupancy at(const Index&) const;
  void set_index(const Index&, Occupancy);
  void integrate_ray(const Vec3& origin, const Vec3& endpoint, double max_range,
                     bool endpoint_is_hit = true);
  // Batch semantics: occupied endpoints take priority over free rays in the same frame.
  void integrate_cloud(const Vec3& origin, const std::vector<Vec3>& endpoints, double max_range,
                       double observation_stamp = 0, const std::vector<std::uint8_t>& ground = {});
  void expire_observations(double now, double maximum_age);
  void seed_verified_free(const Vec3& lower, const Vec3& upper, double stamp, double lifetime = 0);
  VoxelMap inflated(double radius, bool inflate_unknown = false) const;
  // A verified support surface is occupied for normal planning. Only this
  // vertical contact corridor permits that surface; unknown/obstacle cells block.
  void seed_support_plane(const Vec3& lower, const Vec3& upper, double floor_z, double stamp,
                          double lifetime);
  bool ground_contact_corridor_clear(const Vec3& from, const Vec3& to, double radius,
                                     double floor_z, double tolerance) const;
  bool segment_occupied(const Vec3& a, const Vec3& b, double spacing,
                        bool unknown_is_occupied = true, std::size_t* checks = nullptr) const;
  std::vector<Vec3> occupied_centers() const;
  const Vec3& minimum() const noexcept {
    return minimum_;
  }
  const Vec3& maximum() const noexcept {
    return maximum_;
  }
  double resolution() const noexcept {
    return resolution_;
  }
  const std::array<std::size_t, 3>& shape() const noexcept {
    return shape_;
  }

 private:
  bool index(const Vec3&, std::array<std::size_t, 3>&) const noexcept;
  std::size_t flat(const std::array<std::size_t, 3>& i) const noexcept;
  Vec3 minimum_, maximum_;
  double resolution_;
  std::array<std::size_t, 3> shape_{};
  std::vector<Occupancy> cells_;
  std::vector<double> observed_at_;
  std::vector<double> valid_until_;
  double observation_stamp_{};
  double verified_until_{};
};
}  // namespace robotics::navigation
