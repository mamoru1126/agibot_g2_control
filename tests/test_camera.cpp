#include "g2/perception/camera.hpp"

#include <gtest/gtest.h>

using namespace g2;

namespace {

CameraIntrinsics makeCamera(bool distorted) {
  CameraIntrinsics k;
  k.width = 640;
  k.height = 400;
  k.fx = 305.6;
  k.fy = 305.6;
  k.cx = 318.8;
  k.cy = 202.5;
  if (distorted) k.distortion = {-0.05, 0.02, 0.001, -0.0005, -0.003};
  return k;
}

}  // namespace

TEST(Camera, ProjectDeprojectRoundTrip) {
  for (bool distorted : {false, true}) {
    const CameraIntrinsics k = makeCamera(distorted);
    for (double u : {10.0, 200.0, 318.8, 600.0}) {
      for (double v : {5.0, 202.5, 390.0}) {
        const Eigen::Vector3d p = deprojectPixel(k, u, v, 0.8);
        EXPECT_NEAR(p.z(), 0.8, 1e-12);
        const auto px = projectPoint(k, p);
        ASSERT_TRUE(px.has_value());
        EXPECT_NEAR(px->x(), u, 1e-6) << "distorted=" << distorted;
        EXPECT_NEAR(px->y(), v, 1e-6) << "distorted=" << distorted;
      }
    }
  }
}

TEST(Camera, PointBehindCameraIsNotProjected) {
  EXPECT_FALSE(projectPoint(makeCamera(false), Eigen::Vector3d(0.0, 0.0, -1.0)).has_value());
}

TEST(Camera, RayMapMatchesPixelToNormalized) {
  const CameraIntrinsics k = makeCamera(true);
  const cv::Mat rays = computeRayMap(k);
  ASSERT_EQ(rays.rows, k.height);
  ASSERT_EQ(rays.cols, k.width);
  for (int v : {0, 123, 399}) {
    for (int u : {0, 320, 639}) {
      const Eigen::Vector2d xy = pixelToNormalized(k, u, v);
      const cv::Vec2f r = rays.at<cv::Vec2f>(v, u);
      EXPECT_NEAR(r[0], xy.x(), 1e-6);
      EXPECT_NEAR(r[1], xy.y(), 1e-6);
    }
  }
}

TEST(Camera, DepthToMeters) {
  cv::Mat raw(2, 3, CV_16UC1);
  raw.at<uint16_t>(0, 0) = 0;
  raw.at<uint16_t>(0, 1) = 1000;
  raw.at<uint16_t>(0, 2) = 2500;
  raw.at<uint16_t>(1, 0) = 9000;  // beyond max depth
  raw.at<uint16_t>(1, 1) = 1;
  raw.at<uint16_t>(1, 2) = 65535;
  const cv::Mat m = depthToMeters(raw, 0.001, 3.0);
  EXPECT_FLOAT_EQ(m.at<float>(0, 0), 0.0f);
  EXPECT_FLOAT_EQ(m.at<float>(0, 1), 1.0f);
  EXPECT_FLOAT_EQ(m.at<float>(0, 2), 2.5f);
  EXPECT_FLOAT_EQ(m.at<float>(1, 0), 0.0f);
  EXPECT_FLOAT_EQ(m.at<float>(1, 1), 0.001f);
  EXPECT_FLOAT_EQ(m.at<float>(1, 2), 0.0f);
  EXPECT_THROW(depthToMeters(cv::Mat(2, 2, CV_8UC1), 0.001, 3.0), std::invalid_argument);
}

TEST(Camera, RegisterDepthToColor) {
  const CameraIntrinsics k = makeCamera(false);
  cv::Mat depth(k.height, k.width, CV_32FC1, cv::Scalar(1.0f));
  // Identity extrinsics: unchanged.
  const cv::Mat same = registerDepthToColor(depth, k, k, Pose::Identity());
  EXPECT_FLOAT_EQ(same.at<float>(200, 300), 1.0f);
  EXPECT_FLOAT_EQ(same.at<float>(10, 10), 1.0f);
  // Depth camera 5 cm to the right of the colour camera: a plane at 1 m shifts by fx * 0.05 px.
  Pose color_T_depth = Pose::Identity();
  color_T_depth.translation() = Eigen::Vector3d(0.05, 0.0, 0.0);
  const cv::Mat shifted = registerDepthToColor(depth, k, k, color_T_depth);
  const int shift = static_cast<int>(std::lround(k.fx * 0.05));
  EXPECT_FLOAT_EQ(shifted.at<float>(200, 5), 0.0f);  // no data on the left border
  EXPECT_FLOAT_EQ(shifted.at<float>(200, shift + 20), 1.0f);
}
