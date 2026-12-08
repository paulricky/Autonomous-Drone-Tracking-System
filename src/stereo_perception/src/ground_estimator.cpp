#include "stereo_perception/ground_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace robotics::perception {
GroundEstimate GroundEstimator::estimate(const cv::Mat& depth, const cv::Mat& p,
                                         const cv::Matx44d& body_from_camera, cv::Vec3d up,
                                         double fb, double timing_uncertainty) {
  GroundEstimate out;
  if (depth.type() != CV_32FC1 || p.type() != CV_64FC1 || p.rows != 3 || p.cols != 4 ||
      !cv::checkRange(p) || !cv::checkRange(cv::Mat(body_from_camera)) ||
      !cv::checkRange(cv::Mat(up)) || std::abs(cv::norm(up) - 1) > 1e-5 || !std::isfinite(fb) ||
      fb <= 0 || !std::isfinite(timing_uncertainty) || timing_uncertainty < 0 ||
      p.at<double>(0, 0) <= 0 || p.at<double>(1, 1) <= 0)
    return out;
  const double fx = p.at<double>(0, 0), fy = p.at<double>(1, 1), cx = p.at<double>(0, 2),
               cy = p.at<double>(1, 2);
  const int stride = std::max(8, static_cast<int>(std::ceil(std::sqrt(depth.total() / 4800.))));
  std::size_t count = 0;
  for (int y = stride / 2; y < depth.rows && count < points_.size(); y += stride)
    for (int x = stride / 2; x < depth.cols && count < points_.size(); x += stride) {
      const double z = depth.at<float>(y, x);
      if (!std::isfinite(z) || z <= 0 || z > 4)
        continue;
      const auto q = body_from_camera * cv::Vec4d((x - cx) * z / fx, (y - cy) * z / fy, z, 1);
      cv::Vec3d point(q[0], q[1], q[2]);
      if (point.dot(up) >= -.02)
        continue;
      depths_[count] = z;
      points_[count++] = point;
    }
  out.samples = count;
  if (count < 60)
    return out;
  constexpr double tolerance = .025;
  std::size_t best = 0;
  cv::Vec3d best_normal;
  double best_distance = 0;
  // Deterministic hypothesis schedule, independent of process-global RNG state.
  for (std::size_t k = 0; k < 64; ++k) {
    const auto& a = points_[(k * 73) % count];
    auto n = (points_[(k * 151 + count / 3) % count] - a)
                 .cross(points_[(k * 199 + 2 * count / 3) % count] - a);
    const double norm = cv::norm(n);
    if (norm < 1e-6)
      continue;
    n *= 1 / norm;
    if (n.dot(up) < 0)
      n = -n;
    const double distance = -n.dot(a);
    if (n.dot(up) < .94 || distance <= .02)
      continue;
    std::size_t inliers = 0;
    for (std::size_t i = 0; i < count; ++i)
      inliers += std::abs(n.dot(points_[i]) + distance) < tolerance;
    if (inliers > best) {
      best = inliers;
      best_normal = n;
      best_distance = distance;
    }
  }
  out.inlier_fraction = double(best) / count;
  if (best < 60 || out.inlier_fraction < .6) {
    out.detail =
        "ground unavailable: no dominant gravity-aligned plane; inspect texture, occlusion and "
        "attitude";
    return out;
  }
  cv::Vec3d centre{};
  cv::Matx33d covariance = cv::Matx33d::zeros();
  for (std::size_t i = 0; i < count; ++i)
    if (std::abs(best_normal.dot(points_[i]) + best_distance) < tolerance)
      centre += points_[i];
  centre *= 1. / best;
  for (std::size_t i = 0; i < count; ++i)
    if (std::abs(best_normal.dot(points_[i]) + best_distance) < tolerance) {
      auto delta = points_[i] - centre;
      covariance += delta * delta.t() * (1. / best);
    }
  cv::Mat eigenvalues, eigenvectors;
  cv::eigen(cv::Mat(covariance), eigenvalues, eigenvectors);
  auto n = cv::Vec3d(eigenvectors.at<double>(2, 0), eigenvectors.at<double>(2, 1),
                     eigenvectors.at<double>(2, 2));
  if (n.dot(up) < 0)
    n = -n;
  if (n.dot(up) < .94 || eigenvalues.at<double>(1) < .0004) {
    out.detail = "ground unavailable: plane orientation or spatial support inadequate";
    return out;
  }
  out.normal = n;
  out.distance = -n.dot(centre) / n.dot(up);
  // Conservative engineering bound: 0.5 px disparity, 3 m/s timing displacement,
  // correlated plane residuals (never divided by pixel count). Not measured noise.
  double distance_error = 0;
  const cv::Vec3d origin(body_from_camera(0, 3), body_from_camera(1, 3), body_from_camera(2, 3));
  for (std::size_t i = 0; i < count; ++i)
    if (std::abs(n.dot(points_[i] - centre)) < tolerance)
      distance_error = std::max(distance_error, std::abs(n.dot(points_[i] - origin)) * .5 *
                                                    depths_[i] / (fb * n.dot(up)));
  out.variance = std::max(.0001, eigenvalues.at<double>(2)) + distance_error * distance_error +
                 std::pow(3 * timing_uncertainty, 2);
  out.valid = std::isfinite(out.distance) && out.distance > .02 && out.distance <= 4 &&
              std::isfinite(out.variance);
  out.detail = out.valid ? "stereo ground plane; uncertainty is a conservative engineering bound"
                         : "ground unavailable: invalid body-to-plane distance";
  return out;
}
}  // namespace robotics::perception
