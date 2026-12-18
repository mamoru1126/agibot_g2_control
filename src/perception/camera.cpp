#include "g2/perception/camera.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace g2 {
namespace {

struct Distortion {
  double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0, k4 = 0, k5 = 0, k6 = 0;
};

Distortion unpack(const std::vector<double>& d) {
  Distortion out;
  const auto at = [&](size_t i) { return i < d.size() ? d[i] : 0.0; };
  out.k1 = at(0);
  out.k2 = at(1);
  out.p1 = at(2);
  out.p2 = at(3);
  out.k3 = at(4);
  out.k4 = at(5);
  out.k5 = at(6);
  out.k6 = at(7);
  return out;
}

Eigen::Vector2d distort(const Distortion& d, const Eigen::Vector2d& p) {
  const double x = p.x();
  const double y = p.y();
  const double r2 = x * x + y * y;
  const double radial = (1.0 + r2 * (d.k1 + r2 * (d.k2 + r2 * d.k3))) / (1.0 + r2 * (d.k4 + r2 * (d.k5 + r2 * d.k6)));
  return {x * radial + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x),
          y * radial + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y};
}

}  // namespace

bool CameraIntrinsics::hasDistortion() const {
  for (double c : distortion) {
    if (std::abs(c) > 1e-12) return true;
  }
  return false;
}

CameraIntrinsics intrinsicsFromConfig(const CameraConfig& config) {
  CameraIntrinsics k;
  k.width = config.width;
  k.height = config.height;
  k.fx = config.fx;
  k.fy = config.fy;
  k.cx = config.cx;
  k.cy = config.cy;
  k.distortion = config.distortion;
  return k;
}

Eigen::Vector2d normalizedToPixel(const CameraIntrinsics& k, const Eigen::Vector2d& xy) {
  const Eigen::Vector2d d = k.hasDistortion() ? distort(unpack(k.distortion), xy) : xy;
  return {k.fx * d.x() + k.cx, k.fy * d.y() + k.cy};
}

Eigen::Vector2d pixelToNormalized(const CameraIntrinsics& k, double u, double v) {
  const Eigen::Vector2d xd((u - k.cx) / k.fx, (v - k.cy) / k.fy);
  if (!k.hasDistortion()) return xd;
  const Distortion d = unpack(k.distortion);
  Eigen::Vector2d x = xd;
  for (int i = 0; i < 20; ++i) {
    const double r2 = x.squaredNorm();
    const double icdist = (1.0 + r2 * (d.k4 + r2 * (d.k5 + r2 * d.k6))) / (1.0 + r2 * (d.k1 + r2 * (d.k2 + r2 * d.k3)));
    const double dx = 2.0 * d.p1 * x.x() * x.y() + d.p2 * (r2 + 2.0 * x.x() * x.x());
    const double dy = d.p1 * (r2 + 2.0 * x.y() * x.y()) + 2.0 * d.p2 * x.x() * x.y();
    const Eigen::Vector2d next((xd.x() - dx) * icdist, (xd.y() - dy) * icdist);
    if ((next - x).squaredNorm() < 1e-24) {
      x = next;
      break;
    }
    x = next;
  }
  return x;
}

std::optional<Eigen::Vector2d> projectPoint(const CameraIntrinsics& k, const Eigen::Vector3d& p) {
  if (p.z() <= 1e-6) return std::nullopt;
  return normalizedToPixel(k, Eigen::Vector2d(p.x() / p.z(), p.y() / p.z()));
}

Eigen::Vector3d deprojectPixel(const CameraIntrinsics& k, double u, double v, double depth) {
  const Eigen::Vector2d xy = pixelToNormalized(k, u, v);
  return {xy.x() * depth, xy.y() * depth, depth};
}

cv::Mat computeRayMap(const CameraIntrinsics& k) {
  if (!k.valid()) throw std::invalid_argument("computeRayMap: invalid intrinsics");
  cv::Mat rays(k.height, k.width, CV_32FC2);
  for (int v = 0; v < k.height; ++v) {
    auto* row = rays.ptr<cv::Vec2f>(v);
    for (int u = 0; u < k.width; ++u) {
      const Eigen::Vector2d xy = pixelToNormalized(k, u, v);
      row[u] = cv::Vec2f(static_cast<float>(xy.x()), static_cast<float>(xy.y()));
    }
  }
  return rays;
}

cv::Mat depthToMeters(const cv::Mat& depth_u16, double scale, double max_depth) {
  if (depth_u16.type() != CV_16UC1) throw std::invalid_argument("depthToMeters: expected CV_16UC1");
  cv::Mat out(depth_u16.size(), CV_32FC1);
  for (int v = 0; v < depth_u16.rows; ++v) {
    const auto* src = depth_u16.ptr<uint16_t>(v);
    auto* dst = out.ptr<float>(v);
    for (int u = 0; u < depth_u16.cols; ++u) {
      const double z = static_cast<double>(src[u]) * scale;
      dst[u] = (src[u] == 0 || z > max_depth) ? 0.0f : static_cast<float>(z);
    }
  }
  return out;
}

cv::Mat registerDepthToColor(const cv::Mat& depth_m, const CameraIntrinsics& depth_k,
                             const CameraIntrinsics& color_k, const Pose& color_T_depth) {
  if (depth_m.type() != CV_32FC1) throw std::invalid_argument("registerDepthToColor: expected CV_32FC1");
  cv::Mat out(color_k.height, color_k.width, CV_32FC1, cv::Scalar(0.0f));
  const cv::Mat rays = computeRayMap(depth_k);
  const Eigen::Matrix3d r = color_T_depth.linear();
  const Eigen::Vector3d t = color_T_depth.translation();
  for (int v = 0; v < depth_m.rows; ++v) {
    const auto* d = depth_m.ptr<float>(v);
    const auto* ray = rays.ptr<cv::Vec2f>(v);
    for (int u = 0; u < depth_m.cols; ++u) {
      const float z = d[u];
      if (!(z > 0.0f) || !std::isfinite(z)) continue;
      const Eigen::Vector3d p(ray[u][0] * z, ray[u][1] * z, z);
      const Eigen::Vector3d pc = r * p + t;
      const auto px = projectPoint(color_k, pc);
      if (!px) continue;
      const int cu = static_cast<int>(std::lround(px->x()));
      const int cv_ = static_cast<int>(std::lround(px->y()));
      if (cu < 0 || cv_ < 0 || cu >= color_k.width || cv_ >= color_k.height) continue;
      float& dst = out.at<float>(cv_, cu);
      const float zc = static_cast<float>(pc.z());
      if (dst == 0.0f || zc < dst) dst = zc;
    }
  }
  return out;
}

}  // namespace g2
