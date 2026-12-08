#include "robotics_core/voxel_map.hpp"

#include <algorithm>
#include <stdexcept>

namespace robotics::navigation {
void VoxelMap::integrate_cloud(const Vec3& origin, const std::vector<Vec3>& points, double range,
                               double stamp, const std::vector<std::uint8_t>& ground) {
  if (!finite(origin) || !std::isfinite(range) || range <= 0 ||
      (!ground.empty() && ground.size() != points.size()))
    throw std::invalid_argument("invalid occupancy cloud");
  std::vector<unsigned char> evidence(cells_.size(), 0);
  for (std::size_t point_index = 0; point_index < points.size(); ++point_index) {
    const auto& p = points[point_index];
    if (!finite(p))
      continue;
    Vec3 delta = sub(p, origin);
    double distance = norm(delta);
    if (distance <= 0)
      continue;
    const double limit = std::min(distance, range);
    const auto n = std::max<std::size_t>(1, std::size_t(std::ceil(limit / (resolution_ * .5))));
    for (std::size_t i = 0; i < n; ++i) {
      Index idx{};
      if (index(add(origin, mul(delta, (double(i) / n) * limit / distance)), idx))
        evidence[flat(idx)] |= 1;
    }
    Index idx{};
    if (distance <= range && index(p, idx))
      evidence[flat(idx)] |= !ground.empty() && ground[point_index] ? 4 : 2;
  }
  for (std::size_t i = 0; i < cells_.size(); ++i) {
    if (evidence[i]) {
      observed_at_[i] = stamp;
      valid_until_[i] = 0;
    }
    if (evidence[i] & 2)
      cells_[i] = Occupancy::kOccupied;
    else if (evidence[i] & 4)
      cells_[i] = Occupancy::kGround;
    else if (evidence[i] & 1)
      cells_[i] = Occupancy::kFree;
  }
}
VoxelMap::VoxelMap(Vec3 lo, Vec3 hi, double r, Occupancy initial)
    : minimum_(lo), maximum_(hi), resolution_(r) {
  if (!finite(lo) || !finite(hi) || !std::isfinite(r) || r <= 0)
    throw std::invalid_argument("invalid voxel map");
  for (std::size_t i = 0; i < 3; ++i) {
    if (hi[i] <= lo[i])
      throw std::invalid_argument("invalid voxel bounds");
    const double extent = std::ceil((hi[i] - lo[i]) / r);
    if (!std::isfinite(extent) || extent < 1 || extent > 2000000)
      throw std::invalid_argument("voxel extent exceeds bounded Pi memory budget");
    shape_[i] = static_cast<std::size_t>(extent);
  }
  std::size_t count = 1;
  for (auto n : shape_) {
    if (!n || n > 2000000 / count)
      throw std::invalid_argument("voxel map exceeds bounded Pi memory budget");
    count *= n;
  }
  cells_.assign(count, initial);
  observed_at_.assign(cells_.size(), 0);
  valid_until_.assign(cells_.size(), 0);
}
std::size_t VoxelMap::flat(const std::array<std::size_t, 3>& i) const noexcept {
  return (i[0] * shape_[1] + i[1]) * shape_[2] + i[2];
}
bool VoxelMap::index(const Vec3& p, std::array<std::size_t, 3>& out) const noexcept {
  if (!finite(p))
    return false;
  for (std::size_t i = 0; i < 3; ++i) {
    if (p[i] < minimum_[i] || p[i] >= maximum_[i])
      return false;
    out[i] = static_cast<std::size_t>(std::floor((p[i] - minimum_[i]) / resolution_));
    if (out[i] >= shape_[i])
      return false;
  }
  return true;
}
bool VoxelMap::contains(const Vec3& p) const noexcept {
  std::array<std::size_t, 3> i{};
  return index(p, i);
}
bool VoxelMap::world_to_index(const Vec3& p, Index& i) const noexcept {
  return index(p, i);
}
Vec3 VoxelMap::index_center(const Index& i) const {
  if (i[0] >= shape_[0] || i[1] >= shape_[1] || i[2] >= shape_[2])
    throw std::out_of_range("voxel index outside map");
  return {minimum_[0] + (i[0] + .5) * resolution_, minimum_[1] + (i[1] + .5) * resolution_,
          minimum_[2] + (i[2] + .5) * resolution_};
}
Occupancy VoxelMap::at(const Index& i) const {
  if (i[0] >= shape_[0] || i[1] >= shape_[1] || i[2] >= shape_[2])
    throw std::out_of_range("voxel index outside map");
  return cells_[flat(i)];
}
void VoxelMap::set_index(const Index& i, Occupancy v) {
  if (i[0] >= shape_[0] || i[1] >= shape_[1] || i[2] >= shape_[2])
    throw std::out_of_range("voxel index outside map");
  cells_[flat(i)] = v;
  observed_at_[flat(i)] = observation_stamp_;
  valid_until_[flat(i)] = verified_until_;
}
bool VoxelMap::occupied(const Vec3& p, bool unknown) const noexcept {
  std::array<std::size_t, 3> i{};
  if (!index(p, i))
    return true;
  const auto v = cells_[flat(i)];
  return v == Occupancy::kOccupied || v == Occupancy::kGround ||
         (unknown && v == Occupancy::kUnknown);
}
void VoxelMap::set(const Vec3& p, Occupancy v) {
  std::array<std::size_t, 3> i{};
  if (!index(p, i))
    throw std::out_of_range("point outside map");
  cells_[flat(i)] = v;
  observed_at_[flat(i)] = observation_stamp_;
  valid_until_[flat(i)] = verified_until_;
}
void VoxelMap::fill(Occupancy v) noexcept {
  std::fill(cells_.begin(), cells_.end(), v);
  std::fill(observed_at_.begin(), observed_at_.end(), observation_stamp_);
  std::fill(valid_until_.begin(), valid_until_.end(), verified_until_);
}
void VoxelMap::expire_observations(double now, double age) {
  if (!std::isfinite(now) || !std::isfinite(age) || age <= 0)
    throw std::invalid_argument("invalid observation expiry");
  for (std::size_t i = 0; i < cells_.size(); ++i)
    if (observed_at_[i] > 0 &&
        (now < observed_at_[i] ||
         (valid_until_[i] > 0 ? now > valid_until_[i] : now - observed_at_[i] > age))) {
      cells_[i] = Occupancy::kUnknown;
      observed_at_[i] = 0;
      valid_until_[i] = 0;
    }
}
void VoxelMap::seed_verified_free(const Vec3& lo, const Vec3& hi, double stamp, double lifetime) {
  if (!finite(lo) || !finite(hi) || !std::isfinite(stamp) || stamp <= 0)
    throw std::invalid_argument("invalid verified free-space evidence");
  for (int i = 0; i < 3; ++i)
    if (lo[i] >= hi[i])
      throw std::invalid_argument("invalid verified volume");
  if (!std::isfinite(lifetime) || lifetime < 0 || lifetime > 30)
    throw std::invalid_argument("verified launch evidence expires within 30 seconds");
  observation_stamp_ = stamp;
  verified_until_ = lifetime > 0 ? stamp + lifetime : 0;
  fill_box(lo, hi, Occupancy::kFree);
  observation_stamp_ = verified_until_ = 0;
}
void VoxelMap::seed_support_plane(const Vec3& lo, const Vec3& hi, double floor, double stamp,
                                  double lifetime) {
  if (!finite(lo) || !finite(hi) || !std::isfinite(floor) || !std::isfinite(stamp) || stamp <= 0 ||
      !std::isfinite(lifetime) || lifetime <= 0 || lifetime > 30 || floor < lo[2] || floor > hi[2])
    throw std::invalid_argument(
        "support plane requires current verified launch bounds and lifetime");
  for (std::size_t axis = 0; axis < 3; ++axis)
    if (lo[axis] >= hi[axis])
      throw std::invalid_argument("invalid verified support bounds");
  observation_stamp_ = stamp;
  verified_until_ = stamp + lifetime;
  for (std::size_t x = 0; x < shape_[0]; ++x)
    for (std::size_t y = 0; y < shape_[1]; ++y)
      for (std::size_t z = 0; z < shape_[2]; ++z) {
        Index index{x, y, z};
        const auto centre = index_center(index);
        if (centre[0] >= lo[0] && centre[0] <= hi[0] && centre[1] >= lo[1] && centre[1] <= hi[1] &&
            std::abs(centre[2] - floor) <= resolution_ * .5 + 1e-9 &&
            at(index) != Occupancy::kOccupied)
          set_index(index, Occupancy::kGround);
      }
  observation_stamp_ = verified_until_ = 0;
}
bool VoxelMap::ground_contact_corridor_clear(const Vec3& a, const Vec3& b, double radius,
                                             double floor, double tolerance) const {
  if (!finite(a) || !finite(b) || !std::isfinite(radius) || radius <= 0 || !std::isfinite(floor) ||
      !std::isfinite(tolerance) || tolerance <= 0 || std::abs(a[0] - b[0]) > 1e-9 ||
      std::abs(a[1] - b[1]) > 1e-9 || std::min(a[2], b[2]) < floor)
    return false;
  Vec3 lo{a[0] - radius, a[1] - radius, std::max(floor, std::min(a[2], b[2]) - radius)};
  Vec3 hi{a[0] + radius, a[1] + radius, std::max(a[2], b[2]) + radius};
  Index first{}, last{};
  if (!world_to_index(lo, first) || !world_to_index(hi, last))
    return false;
  for (std::size_t x = first[0]; x <= last[0]; ++x)
    for (std::size_t y = first[1]; y <= last[1]; ++y)
      for (std::size_t z = first[2]; z <= last[2]; ++z) {
        Index index{x, y, z};
        const auto value = at(index);
        if (value == Occupancy::kFree)
          continue;
        if (value == Occupancy::kGround &&
            std::abs(index_center(index)[2] - floor) <= tolerance + resolution_ * .5)
          continue;
        return false;
      }
  return true;
}
void VoxelMap::integrate_ray(const Vec3& origin, const Vec3& endpoint, double max_range, bool hit) {
  if (!finite(origin) || !finite(endpoint) || max_range <= 0)
    throw std::invalid_argument("invalid occupancy ray");
  const Vec3 delta = sub(endpoint, origin);
  const double distance = norm(delta);
  if (distance <= 0)
    return;
  const double limit = std::min(distance, max_range);
  const auto samples =
      std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(limit / (resolution_ * .5))));
  for (std::size_t i = 0; i < samples; ++i) {
    Index idx{};
    if (index(add(origin, mul(delta, (double(i) / samples) * limit / distance)), idx))
      set_index(idx, Occupancy::kFree);
  }
  if (hit && distance <= max_range) {
    Index idx{};
    if (index(endpoint, idx))
      set_index(idx, Occupancy::kOccupied);
  }
}
VoxelMap VoxelMap::inflated(double radius, bool inflate_unknown) const {
  if (!std::isfinite(radius) || radius < 0)
    throw std::invalid_argument("negative inflation radius");
  VoxelMap out = *this;
  const int cells =
      static_cast<int>(std::ceil(radius / resolution_)) + (inflate_unknown && radius > 0 ? 1 : 0);
  for (std::size_t x = 0; x < shape_[0]; ++x)
    for (std::size_t y = 0; y < shape_[1]; ++y)
      for (std::size_t z = 0; z < shape_[2]; ++z)
        if (at({x, y, z}) == Occupancy::kOccupied || at({x, y, z}) == Occupancy::kGround ||
            (inflate_unknown && at({x, y, z}) == Occupancy::kUnknown))
          for (int dx = -cells; dx <= cells; ++dx)
            for (int dy = -cells; dy <= cells; ++dy)
              for (int dz = -cells; dz <= cells; ++dz) {
                const int xgap = inflate_unknown ? std::max(0, std::abs(dx) - 1) : std::abs(dx);
                const int ygap = inflate_unknown ? std::max(0, std::abs(dy) - 1) : std::abs(dy);
                const int zgap = inflate_unknown ? std::max(0, std::abs(dz) - 1) : std::abs(dz);
                if (std::sqrt(double(xgap * xgap + ygap * ygap + zgap * zgap)) * resolution_ >
                    radius)
                  continue;
                long nx = long(x) + dx, ny = long(y) + dy, nz = long(z) + dz;
                if (nx >= 0 && ny >= 0 && nz >= 0 && nx < long(shape_[0]) && ny < long(shape_[1]) &&
                    nz < long(shape_[2]))
                  out.set_index({std::size_t(nx), std::size_t(ny), std::size_t(nz)},
                                Occupancy::kOccupied);
              }
  if (inflate_unknown) {
    for (size_t x = 0; x < shape_[0]; ++x)
      for (size_t y = 0; y < shape_[1]; ++y)
        for (size_t z = 0; z < shape_[2]; ++z) {
          auto p = index_center({x, y, z});
          for (size_t axis = 0; axis < 3; ++axis)
            if (p[axis] - minimum_[axis] < radius + resolution_ * .5 ||
                maximum_[axis] - p[axis] < radius + resolution_ * .5)
              out.set_index({x, y, z}, Occupancy::kOccupied);
        }
  }
  return out;
}
void VoxelMap::fill_box(const Vec3& lo, const Vec3& hi, Occupancy v) {
  for (std::size_t x = 0; x < shape_[0]; ++x)
    for (std::size_t y = 0; y < shape_[1]; ++y)
      for (std::size_t z = 0; z < shape_[2]; ++z) {
        Vec3 p{minimum_[0] + (x + .5) * resolution_, minimum_[1] + (y + .5) * resolution_,
               minimum_[2] + (z + .5) * resolution_};
        if (p[0] >= lo[0] && p[0] <= hi[0] && p[1] >= lo[1] && p[1] <= hi[1] && p[2] >= lo[2] &&
            p[2] <= hi[2])
          set_index({x, y, z}, v);
      }
}
bool VoxelMap::segment_occupied(const Vec3& a, const Vec3& b, double spacing, bool unknown,
                                std::size_t* checks) const {
  if (spacing <= 0)
    throw std::invalid_argument("spacing must be positive");
  const auto n =
      std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(norm(sub(b, a)) / spacing)));
  for (std::size_t i = 0; i <= n; ++i) {
    if (checks)
      ++*checks;
    if (occupied(add(a, mul(sub(b, a), double(i) / n)), unknown))
      return true;
  }
  return false;
}
std::vector<Vec3> VoxelMap::occupied_centers() const {
  std::vector<Vec3> out;
  for (std::size_t x = 0; x < shape_[0]; ++x)
    for (std::size_t y = 0; y < shape_[1]; ++y)
      for (std::size_t z = 0; z < shape_[2]; ++z)
        if (cells_[flat({x, y, z})] == Occupancy::kOccupied ||
            cells_[flat({x, y, z})] == Occupancy::kGround)
          out.push_back({minimum_[0] + (x + .5) * resolution_, minimum_[1] + (y + .5) * resolution_,
                         minimum_[2] + (z + .5) * resolution_});
  return out;
}
}  // namespace robotics::navigation
