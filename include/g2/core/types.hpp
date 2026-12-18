// Common types for the G2 left-arm controller.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <string>

namespace g2 {

constexpr int kArmDof = 7;

using Vector7 = Eigen::Matrix<double, kArmDof, 1>;
using Matrix7 = Eigen::Matrix<double, kArmDof, kArmDof>;
using Matrix6x7 = Eigen::Matrix<double, 6, kArmDof>;
using Pose = Eigen::Isometry3d;

// Joint names shared by GDK 4.2.5 and the Genie Sim URDF (base -> wrist order).
inline const std::array<std::string, kArmDof>& leftArmJointNames() {
  static const std::array<std::string, kArmDof> names = {
      "idx21_arm_l_joint1", "idx22_arm_l_joint2", "idx23_arm_l_joint3", "idx24_arm_l_joint4",
      "idx25_arm_l_joint5", "idx26_arm_l_joint6", "idx27_arm_l_joint7"};
  return names;
}

inline const std::array<std::string, kArmDof>& rightArmJointNames() {
  static const std::array<std::string, kArmDof> names = {
      "idx61_arm_r_joint1", "idx62_arm_r_joint2", "idx63_arm_r_joint3", "idx64_arm_r_joint4",
      "idx65_arm_r_joint5", "idx66_arm_r_joint6", "idx67_arm_r_joint7"};
  return names;
}

// GDK arm control modes (SetControlMode()).
enum class ControlMode : int {
  kJointPosition = 1,
  kCartesianImpedance = 2,
  kJointImpedance = 3,
};

}  // namespace g2
