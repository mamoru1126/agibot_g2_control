// Pinhole camera model (OpenCV distortion convention) and RGB-D frame helpers.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/types.hpp"

#include <opencv2/core.hpp>

#include <optional>
#include <vector>

namespace g2 {

struct CameraIntrinsics {
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  // k1, k2, p1, p2[, k3[, k4, k5, k6]] (OpenCV order). Empty = no distortion.
  std::vector<double> distortion;

  bool valid() const { return width > 0 && height > 0 && fx > 0.0 && fy > 0.0; }
  bool hasDistortion() const;
};

CameraIntrinsics intrinsicsFromConfig(const CameraConfig& config);

// Normalized, undistorted image coordinates (x/z, y/z) -> pixel (distortion applied).
Eigen::Vector2d normalizedToPixel(const CameraIntrinsics& k, const Eigen::Vector2d& xy);
// Pixel -> normalized, undistorted image coordinates (iterative inverse of the distortion).
Eigen::Vector2d pixelToNormalized(const CameraIntrinsics& k, double u, double v);

// Point in the optical frame (z forward) -> pixel. nullopt if behind the camera.
std::optional<Eigen::Vector2d> projectPoint(const CameraIntrinsics& k, const Eigen::Vector3d& p);
// Pixel + depth (z, metres) -> point in the optical frame.
Eigen::Vector3d deprojectPixel(const CameraIntrinsics& k, double u, double v, double depth);

// Per-pixel normalized ray directions (CV_32FC2: x/z, y/z), precomputed for fast deprojection.
cv::Mat computeRayMap(const CameraIntrinsics& k);

// Colour image (CV_8UC3, BGR) + depth registered to the colour image (CV_32FC1, metres, 0 = invalid).
struct RgbdFrame {
  cv::Mat color;
  cv::Mat depth;
  CameraIntrinsics intrinsics;
  double stamp = 0.0;  // [s]
};

// 16-bit depth image -> metres (CV_32FC1, 0 = invalid).
cv::Mat depthToMeters(const cv::Mat& depth_u16, double scale, double max_depth);

// Reprojects a depth image taken by a separate depth sensor into the colour camera
// (z-buffered; pixels without data are 0). color_T_depth: depth optical frame in the colour optical frame.
cv::Mat registerDepthToColor(const cv::Mat& depth_m, const CameraIntrinsics& depth_k,
                             const CameraIntrinsics& color_k, const Pose& color_T_depth);

}  // namespace g2
