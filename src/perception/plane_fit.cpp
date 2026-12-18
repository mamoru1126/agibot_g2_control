#include "g2/perception/plane_fit.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace g2 {

double Plane::heightAt(double x, double y) const {
  if (std::abs(normal.z()) < 1e-6) throw std::domain_error("Plane::heightAt: vertical plane");
  return -(offset + normal.x() * x + normal.y() * y) / normal.z();
}

std::optional<Plane> fitPlaneLeastSquares(const std::vector<Eigen::Vector3d>& points,
                                          const std::vector<int>& indices) {
  const size_t n = indices.empty() ? points.size() : indices.size();
  if (n < 3) return std::nullopt;
  const auto at = [&](size_t i) -> const Eigen::Vector3d& {
    return indices.empty() ? points[i] : points[static_cast<size_t>(indices[i])];
  };
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < n; ++i) mean += at(i);
  mean /= static_cast<double>(n);
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d d = at(i) - mean;
    cov += d * d.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
  if (es.info() != Eigen::Success) return std::nullopt;
  Plane plane;
  plane.normal = es.eigenvectors().col(0).normalized();  // smallest eigenvalue
  if (plane.normal.z() < 0.0) plane.normal = -plane.normal;
  plane.offset = -plane.normal.dot(mean);
  return plane;
}

std::optional<PlaneFit> fitPlaneRansac(const std::vector<Eigen::Vector3d>& points, const RansacOptions& options) {
  const int n = static_cast<int>(points.size());
  if (n < std::max(3, options.min_inliers)) return std::nullopt;
  std::mt19937 rng(options.seed);
  std::uniform_int_distribution<int> pick(0, n - 1);
  const double cos_limit = std::cos(options.max_angle);

  std::vector<int> best_inliers;
  for (int it = 0; it < options.iterations; ++it) {
    const int a = pick(rng);
    const int b = pick(rng);
    const int c = pick(rng);
    if (a == b || b == c || a == c) continue;
    Eigen::Vector3d normal = (points[b] - points[a]).cross(points[c] - points[a]);
    const double len = normal.norm();
    if (len < 1e-9) continue;
    normal /= len;
    if (normal.z() < 0.0) normal = -normal;
    if (options.expected_normal && std::abs(normal.dot(options.expected_normal->normalized())) < cos_limit) {
      continue;
    }
    const double offset = -normal.dot(points[a]);
    std::vector<int> inliers;
    for (int i = 0; i < n; ++i) {
      if (std::abs(normal.dot(points[i]) + offset) < options.inlier_threshold) inliers.push_back(i);
    }
    if (inliers.size() > best_inliers.size()) best_inliers.swap(inliers);
  }
  if (static_cast<int>(best_inliers.size()) < options.min_inliers) return std::nullopt;

  const auto refined = fitPlaneLeastSquares(points, best_inliers);
  if (!refined) return std::nullopt;
  if (options.expected_normal && std::abs(refined->normal.dot(options.expected_normal->normalized())) < cos_limit) {
    return std::nullopt;
  }
  PlaneFit fit;
  fit.plane = *refined;
  double sq = 0.0;
  for (int i = 0; i < n; ++i) {
    const double d = fit.plane.signedDistance(points[static_cast<size_t>(i)]);
    if (std::abs(d) < options.inlier_threshold) {
      fit.inliers.push_back(i);
      sq += d * d;
    }
  }
  if (static_cast<int>(fit.inliers.size()) < options.min_inliers) return std::nullopt;
  fit.rms = std::sqrt(sq / static_cast<double>(fit.inliers.size()));
  return fit;
}

}  // namespace g2
