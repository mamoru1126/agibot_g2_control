// External joint torque estimate from the joint torque sensors: tau_ext = effort - g(q).
//
// The G2 controller compensates gravity itself, so the application never commands torque. The
// estimate is only used for monitoring (unexpected contact) and for checking contact phases.
#pragma once

#include "g2/core/robot_model.hpp"
#include "g2/core/types.hpp"

namespace g2 {

class ExternalTorqueEstimator {
 public:
  explicit ExternalTorqueEstimator(const RobotModel& model, double cutoff_hz = 5.0);

  // Quasi-static estimate (inertial terms are ignored: motions are slow). Returns the filtered,
  // bias-corrected value.
  const Vector7& update(const Eigen::VectorXd& q_full, const Vector7& effort, double dt);
  void reset();
  // Uses the current filtered residual as the bias (call while the arm is still).
  void captureBias();
  void clearBias();

  const Vector7& value() const { return value_; }
  const Vector7& bias() const { return bias_; }
  double maxAbs() const { return value_.cwiseAbs().maxCoeff(); }

 private:
  const RobotModel& model_;
  double cutoff_hz_;
  bool initialized_ = false;
  Vector7 raw_filtered_ = Vector7::Zero();
  Vector7 bias_ = Vector7::Zero();
  Vector7 value_ = Vector7::Zero();
};

}  // namespace g2
