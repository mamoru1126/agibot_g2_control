// Collision check of planned arm configurations and trajectories.
// - Environment: the toaster (from the configuration) and the table plane (from the detection).
//   The gripper, wrist camera and the carried bun are approximated by boxes / sample points.
// - Self collision: SelfCollisionModel built from the URDF collision geometry (arm sphere sets,
//   convex hulls of the torso / head / right gripper) plus the gripper boxes and the carried bun.
//   Trajectories are checked continuously: between two configurations every point of the arm
//   moves at most `moving_reach` x (joint path length), which bounds the clearance in between.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/self_collision.hpp"
#include "g2/core/trajectory.hpp"
#include "g2/robot/scene.hpp"

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace g2 {

class CollisionChecker {
 public:
  CollisionChecker(const RobotModel& model, const AppConfig& config);
  ~CollisionChecker();

  // Table surface height (detected); the table is treated as a plane in front of the robot.
  void setTableHeight(double z);
  // Bun carried by the gripper: its geometry (base frame) and the TCP pose when it was grasped.
  void setCarriedBun(const BunGeometry& bun, const Pose& tcp_at_grasp);
  void clearCarriedBun();
  // Margin to the environment (toaster, table).
  void setMargin(double margin) { margin_ = margin; }

  // Clearance between the padded self-collision shapes (negative: overlapping).
  SelfCollisionResult selfClearance(const Eigen::VectorXd& q_full, const Vector7& q_arm,
                                    double cap = std::numeric_limits<double>::infinity()) const;
  // Error when the self clearance is below the planning margin (robot.self_collision_margin).
  std::optional<std::string> checkSelfCollision(const Eigen::VectorXd& q_full, const Vector7& q_arm) const;
  std::optional<std::string> checkEnvironment(const Eigen::VectorXd& q_full, const Vector7& q_arm) const;
  // Both checks.
  std::optional<std::string> checkConfiguration(const Eigen::VectorXd& q_full, const Vector7& q_arm) const;
  // The trajectory may start / end closer to the robot body than the margin (e.g. the starting
  // pose of the real robot), but never overlapping, and never closer than its start / end.
  std::optional<std::string> checkTrajectory(const SampledTrajectory& traj, const Eigen::VectorXd& q_full,
                                             int stride = 3) const;

  double selfMargin() const { return self_margin_; }
  const SelfCollisionModel& selfModel() const { return *self_; }

 private:
  std::optional<std::string> checkSelfTrajectory(const SampledTrajectory& traj, const Eigen::VectorXd& q_full) const;

  const RobotModel& model_;
  AppConfig config_;
  std::unique_ptr<Scene> scene_;
  std::unique_ptr<SelfCollisionModel> self_;
  std::vector<Eigen::Vector3d> bun_points_tcp_;
  double margin_ = 0.002;
  double self_margin_ = 0.01;
};

// Describes a self-collision result in Japanese ("A と B のすき間 -12 mm").
std::string describeSelfCollision(const SelfCollisionResult& r);

}  // namespace g2
