// Pinocchio-based kinematic/dynamic model of the G2 (torso, head, and both arms).
//
// Pinocchio is hidden behind a pimpl so that the rest of the code only sees Eigen types.
// A RobotModel instance is NOT thread-safe (it owns a mutable pinocchio::Data); create one
// instance per thread.
#pragma once

#include "g2/core/types.hpp"

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace g2 {

struct RobotModelOptions {
  std::string urdf_path;
  std::string tcp_frame = "gripper_l_center_link";
  // When the URDF has no `tcp_frame` link, a fixed link is added at `tcp_offset` from this frame.
  std::string tcp_parent_frame = "gripper_l_base_link";
  Pose tcp_offset = Pose::Identity();
  // Joints that stay movable. Empty = waist (5) + head (3) + both arms (14).
  std::vector<std::string> keep_joints;
  // Positions of the locked joints (default 0).
  std::map<std::string, double> lock_values;
};

class RobotModel {
 public:
  explicit RobotModel(const RobotModelOptions& options);
  ~RobotModel();
  RobotModel(const RobotModel&) = delete;
  RobotModel& operator=(const RobotModel&) = delete;
  RobotModel(RobotModel&&) noexcept;
  RobotModel& operator=(RobotModel&&) noexcept;

  static std::vector<std::string> defaultKeepJoints();

  int nq() const;
  int nv() const;
  const std::vector<std::string>& jointNames() const;
  // Index of a joint's coordinate in q (-1 if the joint is not part of the model).
  int jointIndex(const std::string& name) const;
  Eigen::VectorXd neutralConfiguration() const;

  // Copies named joint values into q. Names that are not in the model are ignored.
  void setNamed(Eigen::VectorXd& q, const std::vector<std::string>& names,
                const Eigen::VectorXd& values) const;
  void setNamed(Eigen::VectorXd& q, const std::map<std::string, double>& values) const;

  Vector7 arm(const Eigen::VectorXd& q) const;
  void setArm(Eigen::VectorXd& q, const Vector7& arm_q) const;
  // Extracts the arm part of a velocity / torque vector (size nv).
  Vector7 armTangent(const Eigen::VectorXd& v) const;
  void setArmTangent(Eigen::VectorXd& v, const Vector7& arm_v) const;

  Vector7 armLowerLimits() const;
  Vector7 armUpperLimits() const;
  Vector7 armEffortLimits() const;
  // Intersects the URDF limits with limits reported by the robot at runtime.
  void restrictArmLimits(const Vector7& lower, const Vector7& upper);

  bool hasFrame(const std::string& frame) const;
  Pose framePose(const Eigen::VectorXd& q, const std::string& frame) const;
  // Index of a frame for framePoses() (-1 if the frame does not exist).
  int frameIndex(const std::string& frame) const;
  // Poses of several frames from a single forward-kinematics pass.
  void framePoses(const Eigen::VectorXd& q, const std::vector<int>& frames, std::vector<Pose>& poses) const;
  // Pose of frame `to` expressed in frame `from` (from_T_to).
  Pose relativePose(const Eigen::VectorXd& q, const std::string& from, const std::string& to) const;
  Pose tcpPose(const Eigen::VectorXd& q) const;
  const std::string& tcpFrame() const;

  // Jacobian of the TCP with respect to the 7 arm joints.
  // local = true: expressed in the TCP frame. false: LOCAL_WORLD_ALIGNED (TCP origin, base axes).
  Matrix6x7 tcpJacobian(const Eigen::VectorXd& q, bool local) const;

  // Generalized gravity g(q) (pinocchio::computeGeneralizedGravity, i.e. RNEA(q, 0, 0)).
  Eigen::VectorXd gravity(const Eigen::VectorXd& q) const;
  Vector7 armGravity(const Eigen::VectorXd& q) const;
  // RNEA(q, v, a): full inverse dynamics.
  Eigen::VectorXd inverseDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                  const Eigen::VectorXd& a) const;
  Matrix7 armMassMatrix(const Eigen::VectorXd& q) const;
  // Full (symmetric) joint-space mass matrix, nv x nv.
  Eigen::MatrixXd massMatrix(const Eigen::VectorXd& q) const;
  // ABA forward dynamics for all model joints.
  Eigen::VectorXd forwardDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                  const Eigen::VectorXd& tau) const;

  // Adds a payload (e.g. the grasped bun) rigidly attached to the TCP. com is given in the TCP frame.
  void setPayload(double mass, const Eigen::Vector3d& com_in_tcp);
  void clearPayload();
  double payloadMass() const;

  const RobotModelOptions& options() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace g2
