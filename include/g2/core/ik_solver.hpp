// Damped-least-squares inverse kinematics for the left arm TCP.
#pragma once

#include "g2/core/robot_model.hpp"
#include "g2/core/types.hpp"

#include <vector>

namespace g2 {

struct IkOptions {
  int max_iterations = 300;
  double position_tolerance = 1e-3;   // [m]
  double rotation_tolerance = 1e-2;   // [rad]
  double damping = 0.02;
  double rotation_weight = 0.5;       // [m/rad] weight of the orientation error
  double max_step = 0.25;             // [rad] largest joint change per iteration
  double nullspace_gain = 0.05;       // pull towards the preferred posture
  double limit_gain = 0.05;           // [rad/iteration] nullspace push away from nearby joint limits
  double limit_zone = 0.35;           // [rad] distance from a limit where the push starts
  double limit_margin = 0.05;         // [rad] stay this far from the joint limits
  int random_seeds = 10;
  unsigned rng_seed = 7;
};

struct IkResult {
  bool success = false;
  Vector7 q = Vector7::Zero();
  double position_error = 0.0;
  double rotation_error = 0.0;
  int iterations = 0;
  int target_index = 0;  // which candidate target was reached (solveAny)
};

class IkSolver {
 public:
  explicit IkSolver(const RobotModel& model, IkOptions options = {});

  // Multi-seed solve. `q_full` supplies the non-arm joints (waist, head). The result closest to
  // `reference` (joint-space distance) is returned. `preferred` biases the nullspace motion.
  IkResult solve(const Pose& target, const Eigen::VectorXd& q_full, const Vector7& reference,
                 const Vector7* preferred = nullptr) const;

  // Tries every candidate target (e.g. a grasp and its flipped variant) and returns the best
  // solution. Earlier candidates win ties: `candidate_penalty` [rad] is added per index.
  IkResult solveAny(const std::vector<Pose>& targets, const Eigen::VectorXd& q_full,
                    const Vector7& reference, double candidate_penalty = 0.5) const;

  // Single-seed solve (used for following Cartesian paths from a nearby configuration).
  // Tolerances <= 0 use the solver options. With use_nullspace = false only the pose error is reduced
  // (no posture / joint-limit terms), which keeps consecutive path samples consistent.
  IkResult solveFrom(const Pose& target, const Eigen::VectorXd& q_full, const Vector7& seed,
                     int max_iterations, const Vector7* preferred = nullptr, double position_tolerance = -1.0,
                     double rotation_tolerance = -1.0, bool use_nullspace = true) const;

  // Self-motion (nullspace of the TCP Jacobian) that moves away from nearby joint limits and towards
  // `preferred`, limited to `max_step` [rad]. Does not change the TCP pose to first order.
  Vector7 nullspaceStep(const Eigen::VectorXd& q_full, const Vector7& q_arm, const Vector7& preferred,
                        double max_step) const;

  // Smallest distance to a (margin-reduced) joint limit [rad].
  double limitMargin(const Vector7& q) const;

  // Pose error (position [m], rotation [rad]) of `q_arm` with respect to `target`.
  void poseError(const Pose& target, const Eigen::VectorXd& q_full, const Vector7& q_arm,
                 double& position_error, double& rotation_error) const;

  const IkOptions& options() const { return options_; }
  Vector7 lowerBound() const;
  Vector7 upperBound() const;
  Vector7 clampToLimits(const Vector7& q) const;

 private:
  const RobotModel& model_;
  IkOptions options_;
};

}  // namespace g2
