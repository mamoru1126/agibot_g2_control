// Detection of a round bun on a table from an RGB-D frame.
//
// 1. Colour segmentation (HSV) -> largest blob.
// 2. Table height from the depth ring around the blob (RANSAC plane, normal close to +z).
// 3. Dome model fit to the 3-D points of the blob:
//      ((x-cx)^2 + (y-cy)^2) / a^2 + (z - z_table)^2 / h^2 = 1,  z >= z_table
//    which gives the centre, diameter (2a) and height (h) even though only the side facing the
//    camera is visible.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/types.hpp"
#include "g2/perception/camera.hpp"

#include <opencv2/core.hpp>

#include <optional>
#include <string>

namespace g2 {

struct BunDetection {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();  // centre of the bun volume, base frame
  double diameter = 0.0;
  double height = 0.0;
  double table_z = 0.0;
  double fit_rms = 0.0;  // RMS of the normalized dome residual
  int num_points = 0;
  int pixel_area = 0;
  Eigen::Vector2d pixel_centroid = Eigen::Vector2d::Zero();

  Eigen::Vector3d bottomCenter() const { return {center.x(), center.y(), table_z}; }
};

class BunDetector {
 public:
  explicit BunDetector(BunDetectionConfig config);

  // Binary mask (CV_8UC1, 255 = bun) of the largest bun-coloured blob. Empty mask if none.
  cv::Mat segment(const cv::Mat& bgr) const;

  // base_T_optical: pose of the colour camera optical frame in the robot base frame.
  std::optional<BunDetection> detect(const RgbdFrame& frame, const Pose& base_T_optical,
                                     std::string* failure_reason = nullptr) const;

  const BunDetectionConfig& config() const { return config_; }

 private:
  BunDetectionConfig config_;
};

}  // namespace g2
