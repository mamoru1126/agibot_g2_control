#include "g2/perception/bun_detector.hpp"

#include "g2/perception/plane_fit.hpp"

#include <opencv2/imgproc.hpp>

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

namespace g2 {
namespace {

double percentile(std::vector<double> values, double p) {
  if (values.empty()) return 0.0;
  const size_t k = static_cast<size_t>(std::clamp(p, 0.0, 1.0) * static_cast<double>(values.size() - 1));
  std::nth_element(values.begin(), values.begin() + static_cast<long>(k), values.end());
  return values[k];
}

cv::Mat ellipseKernel(int size) {
  size = std::max(1, size | 1);
  return cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(size, size));
}

struct DomeFit {
  double cx = 0.0, cy = 0.0, a = 0.0, h = 0.0;
  double rms = 0.0;
};

double domeCost(const std::vector<Eigen::Vector3d>& pts, double z0, const Eigen::Vector4d& p) {
  double cost = 0.0;
  for (const auto& q : pts) {
    const double dx = q.x() - p[0];
    const double dy = q.y() - p[1];
    const double dz = q.z() - z0;
    const double s = std::sqrt((dx * dx + dy * dy) / (p[2] * p[2]) + (dz * dz) / (p[3] * p[3]));
    cost += (s - 1.0) * (s - 1.0);
  }
  return cost;
}

DomeFit fitDome(const std::vector<Eigen::Vector3d>& pts, double z0, const Eigen::Vector4d& initial) {
  Eigen::Vector4d p = initial;
  const auto clampParams = [](Eigen::Vector4d& v) {
    v[2] = std::clamp(v[2], 0.01, 0.25);
    v[3] = std::clamp(v[3], 0.005, 0.25);
  };
  clampParams(p);
  double cost = domeCost(pts, z0, p);
  double mu = 1e-3;
  for (int iter = 0; iter < 60; ++iter) {
    Eigen::Matrix4d jtj = Eigen::Matrix4d::Zero();
    Eigen::Vector4d jtr = Eigen::Vector4d::Zero();
    for (const auto& q : pts) {
      const double dx = q.x() - p[0];
      const double dy = q.y() - p[1];
      const double dz = q.z() - z0;
      const double a2 = p[2] * p[2];
      const double h2 = p[3] * p[3];
      const double s = std::max(1e-9, std::sqrt((dx * dx + dy * dy) / a2 + (dz * dz) / h2));
      const double r = s - 1.0;
      Eigen::Vector4d j;
      j << -dx / (a2 * s), -dy / (a2 * s), -(dx * dx + dy * dy) / (a2 * p[2] * s), -(dz * dz) / (h2 * p[3] * s);
      jtj += j * j.transpose();
      jtr += j * r;
    }
    Eigen::Matrix4d lhs = jtj;
    lhs.diagonal() += mu * jtj.diagonal() + Eigen::Vector4d::Constant(1e-12);
    const Eigen::Vector4d delta = lhs.ldlt().solve(-jtr);
    Eigen::Vector4d candidate = p + delta;
    clampParams(candidate);
    const double new_cost = domeCost(pts, z0, candidate);
    if (new_cost < cost) {
      p = candidate;
      const bool converged = (cost - new_cost) < 1e-12 || delta.norm() < 1e-8;
      cost = new_cost;
      mu = std::max(mu / 3.0, 1e-9);
      if (converged) break;
    } else {
      mu *= 4.0;
      if (mu > 1e6) break;
    }
  }
  DomeFit fit;
  fit.cx = p[0];
  fit.cy = p[1];
  fit.a = p[2];
  fit.h = p[3];
  fit.rms = std::sqrt(cost / static_cast<double>(std::max<size_t>(1, pts.size())));
  return fit;
}

}  // namespace

BunDetector::BunDetector(BunDetectionConfig config) : config_(std::move(config)) {}

cv::Mat BunDetector::segment(const cv::Mat& bgr) const {
  cv::Mat mask(bgr.size(), CV_8UC1, cv::Scalar(0));
  if (bgr.empty() || bgr.type() != CV_8UC3) return mask;
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  cv::Mat raw;
  cv::inRange(hsv, cv::Scalar(config_.hsv_low[0], config_.hsv_low[1], config_.hsv_low[2]),
              cv::Scalar(config_.hsv_high[0], config_.hsv_high[1], config_.hsv_high[2]), raw);
  const cv::Mat kernel = ellipseKernel(config_.morph_kernel);
  cv::morphologyEx(raw, raw, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(raw, raw, cv::MORPH_CLOSE, kernel);

  cv::Mat labels, stats, centroids;
  const int n = cv::connectedComponentsWithStats(raw, labels, stats, centroids, 8, CV_32S);
  int best = -1;
  int best_area = 0;
  for (int i = 1; i < n; ++i) {
    const int area = stats.at<int>(i, cv::CC_STAT_AREA);
    if (area >= config_.min_area_px && area > best_area) {
      best = i;
      best_area = area;
    }
  }
  if (best > 0) mask = (labels == best);
  return mask;
}

std::optional<BunDetection> BunDetector::detect(const RgbdFrame& frame, const Pose& base_T_optical,
                                                std::string* failure_reason) const {
  const auto fail = [&](const std::string& why) -> std::optional<BunDetection> {
    if (failure_reason) *failure_reason = why;
    return std::nullopt;
  };
  if (frame.color.empty() || frame.depth.empty()) return fail("empty image");
  if (frame.depth.type() != CV_32FC1) return fail("depth must be CV_32FC1 [m]");
  if (frame.depth.size() != frame.color.size()) return fail("depth is not registered to the colour image");
  if (!frame.intrinsics.valid()) return fail("invalid camera intrinsics");

  const cv::Mat mask = segment(frame.color);
  const int area = cv::countNonZero(mask);
  if (area < config_.min_area_px) return fail("no bun-coloured region found");

  cv::Mat inner, near_band, far_band;
  cv::erode(mask, inner, ellipseKernel(5));
  cv::dilate(mask, near_band, ellipseKernel(7));
  cv::dilate(mask, far_band, ellipseKernel(7 + 2 * config_.support_band_px));
  const cv::Mat ring = far_band & ~near_band;

  const cv::Mat rays = computeRayMap(frame.intrinsics);
  const Eigen::Matrix3d r = base_T_optical.linear();
  const Eigen::Vector3d t = base_T_optical.translation();
  std::vector<Eigen::Vector3d> bun_pts, ring_pts;
  for (int v = 0; v < frame.depth.rows; ++v) {
    const auto* d = frame.depth.ptr<float>(v);
    const auto* ray = rays.ptr<cv::Vec2f>(v);
    const auto* in = inner.ptr<uint8_t>(v);
    const auto* rg = ring.ptr<uint8_t>(v);
    for (int u = 0; u < frame.depth.cols; ++u) {
      if (!in[u] && !rg[u]) continue;
      const float z = d[u];
      if (!(z > 0.0f) || !std::isfinite(z) || z > config_.max_depth) continue;
      const Eigen::Vector3d p = r * Eigen::Vector3d(ray[u][0] * z, ray[u][1] * z, z) + t;
      (in[u] ? bun_pts : ring_pts).push_back(p);
    }
  }
  if (bun_pts.size() < 30) return fail("too few depth points on the bun");
  if (ring_pts.size() < 30) return fail("table not visible around the bun");

  Eigen::Vector2d mean_xy = Eigen::Vector2d::Zero();
  for (const auto& p : bun_pts) mean_xy += p.head<2>();
  mean_xy /= static_cast<double>(bun_pts.size());

  RansacOptions ransac;
  ransac.inlier_threshold = 0.006;
  ransac.iterations = 200;
  ransac.min_inliers = 20;
  ransac.expected_normal = Eigen::Vector3d::UnitZ();
  ransac.max_angle = 0.25;
  double table_z = 0.0;
  if (const auto plane = fitPlaneRansac(ring_pts, ransac)) {
    table_z = plane->plane.heightAt(mean_xy.x(), mean_xy.y());
  } else {
    std::vector<double> zs;
    zs.reserve(ring_pts.size());
    for (const auto& p : ring_pts) zs.push_back(p.z());
    table_z = percentile(zs, 0.5);
  }

  std::vector<Eigen::Vector3d> pts;
  pts.reserve(bun_pts.size());
  for (const auto& p : bun_pts) {
    if (p.z() > table_z + 0.004 && p.z() < table_z + config_.max_height + 0.03) pts.push_back(p);
  }
  if (pts.size() < 30) return fail("bun points are not above the table");

  std::vector<double> xs, ys, zs;
  for (const auto& p : pts) {
    xs.push_back(p.x());
    ys.push_back(p.y());
    zs.push_back(p.z());
  }
  const double x_range = percentile(xs, 0.98) - percentile(xs, 0.02);
  const double y_range = percentile(ys, 0.98) - percentile(ys, 0.02);
  Eigen::Vector4d initial;
  initial << percentile(xs, 0.5), percentile(ys, 0.5), 0.5 * std::max(x_range, y_range),
      percentile(zs, 0.97) - table_z;
  const DomeFit fit = fitDome(pts, table_z, initial);

  BunDetection det;
  det.diameter = 2.0 * fit.a;
  det.height = fit.h;
  det.table_z = table_z;
  det.center = Eigen::Vector3d(fit.cx, fit.cy, table_z + 0.5 * fit.h);
  det.fit_rms = fit.rms;
  det.num_points = static_cast<int>(pts.size());
  det.pixel_area = area;
  const cv::Moments m = cv::moments(mask, true);
  if (m.m00 > 0.0) det.pixel_centroid = Eigen::Vector2d(m.m10 / m.m00, m.m01 / m.m00);

  std::ostringstream os;
  if (det.diameter < config_.min_diameter || det.diameter > config_.max_diameter) {
    os << "diameter " << det.diameter << " m out of range";
    return fail(os.str());
  }
  if (det.height < config_.min_height || det.height > config_.max_height) {
    os << "height " << det.height << " m out of range";
    return fail(os.str());
  }
  if (det.fit_rms > 0.2) {
    os << "dome fit residual too large (" << det.fit_rms << ")";
    return fail(os.str());
  }
  return det;
}

}  // namespace g2
