#include "g2/core/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g2 {

Pose makePose(const Eigen::Vector3d& translation, const Eigen::Quaterniond& rotation) {
  Pose pose = Pose::Identity();
  pose.linear() = rotation.normalized().toRotationMatrix();
  pose.translation() = translation;
  return pose;
}

Eigen::Quaterniond quaternionFromXyzw(const std::vector<double>& xyzw) {
  if (xyzw.size() != 4) {
    throw std::invalid_argument("quaternion must have 4 elements [x, y, z, w]");
  }
  Eigen::Quaterniond q(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  if (q.norm() < 1e-9) {
    throw std::invalid_argument("quaternion has zero norm");
  }
  return q.normalized();
}

Eigen::Matrix3d sideGraspRotation(double yaw, double pitch) {
  const Eigen::Vector3d z(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), -std::sin(pitch));
  const Eigen::Vector3d x(std::sin(yaw), -std::cos(yaw), 0.0);
  const Eigen::Vector3d y = z.cross(x);
  Eigen::Matrix3d r;
  r.col(0) = x;
  r.col(1) = y;
  r.col(2) = z;
  return r;
}

double minimumJerk(double s) {
  s = std::clamp(s, 0.0, 1.0);
  return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

Pose interpolatePose(const Pose& a, const Pose& b, double s) {
  s = std::clamp(s, 0.0, 1.0);
  const Eigen::Quaterniond qa(a.linear());
  const Eigen::Quaterniond qb(b.linear());
  Pose out = Pose::Identity();
  out.linear() = qa.slerp(s, qb).toRotationMatrix();
  out.translation() = (1.0 - s) * a.translation() + s * b.translation();
  return out;
}

double rotationAngle(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  const Eigen::AngleAxisd aa(a.transpose() * b);
  return std::abs(aa.angle());
}

double wrapAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

}  // namespace g2
