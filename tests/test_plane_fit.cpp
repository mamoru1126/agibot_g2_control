#include "g2/perception/plane_fit.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <random>

using namespace g2;

namespace {

std::vector<Eigen::Vector3d> noisyPlane(const Eigen::Vector3d& n, double offset, int count, double noise,
                                        unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> uni(-0.3, 0.3);
  std::normal_distribution<double> gauss(0.0, noise);
  const Eigen::Vector3d nn = n.normalized();
  const Eigen::Vector3d a = nn.unitOrthogonal();
  const Eigen::Vector3d b = nn.cross(a);
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i < count; ++i) pts.push_back(-offset * nn + uni(rng) * a + uni(rng) * b + gauss(rng) * nn);
  return pts;
}

}  // namespace

TEST(PlaneFit, LeastSquaresRecoversPlane) {
  const auto pts = noisyPlane({0.0, 0.0, 1.0}, -0.8, 200, 0.0, 1);
  const auto plane = fitPlaneLeastSquares(pts);
  ASSERT_TRUE(plane);
  EXPECT_NEAR(plane->normal.z(), 1.0, 1e-9);
  EXPECT_NEAR(plane->heightAt(0.1, -0.2), 0.8, 1e-9);
  EXPECT_FALSE(fitPlaneLeastSquares({Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()}));
}

TEST(PlaneFit, RansacIgnoresOutliers) {
  auto pts = noisyPlane(Eigen::Vector3d(0.05, -0.03, 1.0), -0.8, 400, 0.001, 2);
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> uni(0.0, 0.3);
  for (int i = 0; i < 150; ++i) pts.emplace_back(uni(rng), uni(rng), 0.8 + 0.02 + uni(rng));  // clutter above
  RansacOptions opt;
  opt.inlier_threshold = 0.004;
  opt.expected_normal = Eigen::Vector3d::UnitZ();
  const auto fit = fitPlaneRansac(pts, opt);
  ASSERT_TRUE(fit);
  EXPECT_GT(fit->plane.normal.dot(Eigen::Vector3d(0.05, -0.03, 1.0).normalized()), 0.9999);
  EXPECT_GE(fit->inliers.size(), 380u);
  EXPECT_LT(fit->rms, 0.002);
}

TEST(PlaneFit, ExpectedNormalRejectsWalls) {
  const auto wall = noisyPlane({1.0, 0.0, 0.0}, -0.5, 300, 0.0005, 4);
  RansacOptions opt;
  opt.expected_normal = Eigen::Vector3d::UnitZ();
  opt.max_angle = 0.3;
  EXPECT_FALSE(fitPlaneRansac(wall, opt));
  opt.expected_normal.reset();
  EXPECT_TRUE(fitPlaneRansac(wall, opt));
}
