// Small geometry helpers (poses, grasp orientations, interpolation).
#pragma once

#include "g2/core/types.hpp"

#include <vector>

namespace g2 {

Pose makePose(const Eigen::Vector3d& translation, const Eigen::Quaterniond& rotation);

// Quaternion from a [x, y, z, w] list (the order used by GDK, ROS and the config file).
Eigen::Quaterniond quaternionFromXyzw(const std::vector<double>& xyzw);

// Orientation of the TCP (gripper_l_center_link) for a side grasp.
//   z axis (approach)  = (cos p cos yaw, cos p sin yaw, -sin p): horizontal direction `yaw`,
//                        tilted down by `pitch`
//   x axis (fingers)   = horizontal, perpendicular to the approach
//   y axis             = z cross x, pointing (mostly) down. The OmniPicker wrist camera sits on the
//                        -y side of the TCP, so it ends up above the gripper.
Eigen::Matrix3d sideGraspRotation(double yaw, double pitch = 0.0);

// Smooth 0..1 profile (minimum jerk) used for Cartesian interpolation.
double minimumJerk(double s);

// Interpolate between two poses (linear position, slerp rotation), s in [0, 1].
Pose interpolatePose(const Pose& a, const Pose& b, double s);

// Rotation angle between two orientations [rad].
double rotationAngle(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b);

double wrapAngle(double a);

}  // namespace g2
