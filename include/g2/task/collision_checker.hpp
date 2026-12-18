// Coarse collision check of planned arm trajectories against the toaster (from the configuration)
// and the table plane (from the detection). The gripper, wrist camera and the carried bun are
// approximated by boxes / sample points, the forearm by spheres around the joint origins.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/trajectory.hpp"
#include "g2/robot/scene.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace g2 {

class CollisionChecker {
 public:
  CollisionChecker(const RobotModel& model, const AppConfig& config);

  // Table surface height (detected); the table is treated as a plane in front of the robot.
  void setTableHeight(double z);
  // Bun carried by the gripper: its geometry (base frame) and the TCP pose when it was grasped.
  void setCarriedBun(const BunGeometry& bun, const Pose& tcp_at_grasp);
  void clearCarriedBun() { bun_points_tcp_.clear(); }
  void setMargin(double margin) { margin_ = margin; }

  std::optional<std::string> checkConfiguration(const Eigen::VectorXd& q_full, const Vector7& q_arm) const;
  std::optional<std::string> checkTrajectory(const SampledTrajectory& traj, const Eigen::VectorXd& q_full,
                                             int stride = 3) const;

 private:
  const RobotModel& model_;
  AppConfig config_;
  std::unique_ptr<Scene> scene_;
  std::vector<Eigen::Vector3d> bun_points_tcp_;
  double margin_ = 0.002;
};

}  // namespace g2
