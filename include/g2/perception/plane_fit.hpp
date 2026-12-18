// Plane fitting (least squares and RANSAC).
#pragma once

#include <Eigen/Core>

#include <optional>
#include <vector>

namespace g2 {

struct Plane {
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();  // unit length
  double offset = 0.0;                                // normal . p + offset = 0

  double signedDistance(const Eigen::Vector3d& p) const { return normal.dot(p) + offset; }
  // Height of the plane at (x, y); requires a non-vertical plane.
  double heightAt(double x, double y) const;
};

struct PlaneFit {
  Plane plane;
  std::vector<int> inliers;
  double rms = 0.0;
};

// Total least squares fit through the selected points (all points if `indices` is empty).
std::optional<Plane> fitPlaneLeastSquares(const std::vector<Eigen::Vector3d>& points,
                                          const std::vector<int>& indices = {});

struct RansacOptions {
  double inlier_threshold = 0.005;  // [m]
  int iterations = 200;
  int min_inliers = 30;
  unsigned seed = 1;
  // When set, only planes whose normal is within `max_angle` of `expected_normal` are accepted.
  std::optional<Eigen::Vector3d> expected_normal;
  double max_angle = 0.3;  // [rad]
};

std::optional<PlaneFit> fitPlaneRansac(const std::vector<Eigen::Vector3d>& points, const RansacOptions& options);

}  // namespace g2
