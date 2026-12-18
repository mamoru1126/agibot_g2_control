#include "g2/core/geometry.hpp"
#include "g2/perception/bun_detector.hpp"
#include "g2/robot/scene.hpp"

#include "test_utils.hpp"

#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

using namespace g2;

namespace {

class BunDetectorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    cfg = test::loadDefaultConfig();
    model = std::make_unique<RobotModel>(test::modelOptions(cfg));
    scene = std::make_unique<Scene>(cfg);
    q = test::initialConfiguration(*model, cfg);
  }

  Pose headCameraPose() const {
    Pose mount = Pose::Identity();
    mount.linear() = cfg.head_camera.rotation.toRotationMatrix();
    mount.translation() = cfg.head_camera.translation;
    return model->framePose(q, cfg.head_camera.parent_frame) * mount;
  }

  RgbdFrame render(const Pose& cam, const CameraConfig& c, const BunGeometry* bun, double noise = 0.001) {
    RgbdFrame f;
    f.intrinsics = intrinsicsFromConfig(c);
    std::mt19937 rng(7);
    scene->render(f.intrinsics, cam, bun, noise, rng, f.color, f.depth);
    return f;
  }

  BunGeometry bunAt(double x, double y) const {
    BunGeometry b;
    b.diameter = cfg.scene.bun_diameter;
    b.height = cfg.scene.bun_height;
    b.bottom = Eigen::Vector3d(x, y, cfg.scene.table_height);
    return b;
  }

  AppConfig cfg;
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<Scene> scene;
  Eigen::VectorXd q;
};

TEST_F(BunDetectorTest, HeadCameraFindsTheBun) {
  const BunDetector detector(cfg.bun);
  const Pose cam = headCameraPose();
  for (const auto& xy : {Eigen::Vector2d(0.55, 0.30), Eigen::Vector2d(0.50, 0.20), Eigen::Vector2d(0.62, 0.38),
                         Eigen::Vector2d(0.47, 0.35)}) {
    const BunGeometry bun = bunAt(xy.x(), xy.y());
    const RgbdFrame frame = render(cam, cfg.head_camera, &bun);
    std::string reason;
    const auto det = detector.detect(frame, cam, &reason);
    ASSERT_TRUE(det.has_value()) << reason << " at " << xy.transpose();
    EXPECT_NEAR((det->center.head<2>() - xy).norm(), 0.0, 0.005) << xy.transpose();
    EXPECT_NEAR(det->table_z, cfg.scene.table_height, 0.003);
    EXPECT_NEAR(det->diameter, bun.diameter, 0.005);
    EXPECT_NEAR(det->height, bun.height, 0.005);
    EXPECT_NEAR(det->center.z(), cfg.scene.table_height + 0.5 * bun.height, 0.004);
  }
}

TEST_F(BunDetectorTest, WristCameraFindsTheBunFromPregrasp) {
  const BunDetector detector(cfg.bun);
  const BunGeometry bun = bunAt(0.55, 0.30);
  // TCP 0.15 m in front of the bun along the approach direction.
  const Eigen::Matrix3d r = sideGraspRotation(0.4, cfg.task.approach_pitch);
  const Eigen::Vector3d grasp(0.55, 0.30, cfg.scene.table_height + 0.036);
  const Pose tcp = makePose(grasp - 0.15 * r.col(2), Eigen::Quaterniond(r));
  const Pose tcp_T_flange = model->relativePose(q, cfg.robot.tcp_frame, "arm_l_end_link");
  Pose mount = Pose::Identity();
  mount.linear() = cfg.hand_camera.rotation.toRotationMatrix();
  mount.translation() = cfg.hand_camera.translation;
  const Pose cam = tcp * tcp_T_flange * mount;
  const RgbdFrame frame = render(cam, cfg.hand_camera, &bun);
  std::string reason;
  const auto det = detector.detect(frame, cam, &reason);
  ASSERT_TRUE(det.has_value()) << reason;
  EXPECT_NEAR((det->center.head<2>() - Eigen::Vector2d(0.55, 0.30)).norm(), 0.0, 0.004);
  EXPECT_NEAR(det->diameter, bun.diameter, 0.004);
}

TEST_F(BunDetectorTest, NoBunIsReported) {
  const BunDetector detector(cfg.bun);
  const Pose cam = headCameraPose();
  const RgbdFrame frame = render(cam, cfg.head_camera, nullptr);
  std::string reason;
  EXPECT_FALSE(detector.detect(frame, cam, &reason).has_value());
  EXPECT_FALSE(reason.empty());
}

TEST_F(BunDetectorTest, RejectsUnregisteredDepth) {
  const BunDetector detector(cfg.bun);
  RgbdFrame frame;
  frame.color = cv::Mat(100, 100, CV_8UC3, cv::Scalar(0, 0, 0));
  frame.depth = cv::Mat(50, 50, CV_32FC1, cv::Scalar(1.0f));
  frame.intrinsics = intrinsicsFromConfig(cfg.head_camera);
  std::string reason;
  EXPECT_FALSE(detector.detect(frame, Pose::Identity(), &reason).has_value());
  EXPECT_NE(reason.find("registered"), std::string::npos);
}

TEST_F(BunDetectorTest, SegmentationPicksTheLargestBunColouredBlob) {
  const BunDetector detector(cfg.bun);
  cv::Mat img(200, 300, CV_8UC3, cv::Scalar(160, 170, 178));        // grey table (BGR)
  cv::circle(img, cv::Point(80, 100), 30, cv::Scalar(60, 130, 196), cv::FILLED);   // bun
  cv::circle(img, cv::Point(230, 60), 8, cv::Scalar(60, 130, 196), cv::FILLED);    // crumb (smaller)
  cv::rectangle(img, cv::Point(200, 120), cv::Point(280, 190), cv::Scalar(40, 38, 38), cv::FILLED);  // toaster
  const cv::Mat mask = detector.segment(img);
  EXPECT_EQ(mask.at<uint8_t>(100, 80), 255);
  EXPECT_EQ(mask.at<uint8_t>(60, 230), 0);
  EXPECT_EQ(mask.at<uint8_t>(150, 240), 0);
  EXPECT_NEAR(cv::countNonZero(mask), M_PI * 30 * 30, 0.1 * M_PI * 30 * 30);
}

}  // namespace
