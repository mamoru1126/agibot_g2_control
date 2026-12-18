// Joint trajectories sampled at the servo rate.
#pragma once

#include "g2/core/ik_solver.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/types.hpp"

#include <optional>
#include <string>
#include <vector>

namespace g2 {

// Arm joint positions sampled every `dt` seconds. points.front() is the start, points.back() the goal.
struct SampledTrajectory {
  double dt = 0.01;
  std::vector<Vector7> points;

  bool empty() const { return points.empty(); }
  double duration() const { return points.size() < 2 ? 0.0 : dt * static_cast<double>(points.size() - 1); }
  const Vector7& goal() const { return points.back(); }
  // Largest joint speed [rad/s] between consecutive samples.
  double maxJointSpeed() const;
  void append(const SampledTrajectory& other);  // skips other's first point if it equals our last
};

struct JointMoveLimits {
  double max_velocity = 0.6;      // [rad/s]
  double max_acceleration = 1.5;  // [rad/s^2]
  double min_duration = 0.5;      // [s]
};

// Duration needed for a minimum-jerk (quintic) move that respects the velocity/acceleration limits.
double minimumJerkDuration(const Vector7& q0, const Vector7& q1, const JointMoveLimits& limits);

// Minimum-jerk joint move from q0 to q1 (zero velocity/acceleration at both ends).
SampledTrajectory planJointMove(const Vector7& q0, const Vector7& q1, const JointMoveLimits& limits,
                                double dt);

// Constant hold (q repeated for `duration`).
SampledTrajectory planHold(const Vector7& q, double duration, double dt);

struct CartesianMoveOptions {
  double linear_speed = 0.05;    // [m/s] average
  double angular_speed = 0.5;    // [rad/s] average
  double min_duration = 0.6;     // [s]
  double max_joint_step = 0.05;  // [rad] largest allowed joint jump between samples
  int ik_iterations = 100;
  // Tight tolerances keep consecutive samples consistent (IK noise would show up as joint speed).
  double ik_position_tolerance = 1e-5;  // [m]
  double ik_rotation_tolerance = 1e-4;  // [rad]
  double nullspace_step = 0.002;        // [rad] per sample, joint-limit avoidance along the path
  JointMoveLimits limits;
};

struct CartesianPlanResult {
  bool success = false;
  std::string error;
  SampledTrajectory trajectory;
};

// Straight-line TCP motion (minimum-jerk timing, slerp orientation) solved with IK at every sample,
// starting from the arm configuration `q_start` (whose FK must be `start`).
CartesianPlanResult planCartesianLine(const RobotModel& model, const IkSolver& ik,
                                      const Eigen::VectorXd& q_full, const Vector7& q_start,
                                      const Pose& goal, const CartesianMoveOptions& options, double dt);

}  // namespace g2
