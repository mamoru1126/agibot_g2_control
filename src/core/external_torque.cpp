#include "g2/core/external_torque.hpp"

#include <algorithm>
#include <cmath>

namespace g2 {

ExternalTorqueEstimator::ExternalTorqueEstimator(const RobotModel& model, double cutoff_hz)
    : model_(model), cutoff_hz_(cutoff_hz) {}

const Vector7& ExternalTorqueEstimator::update(const Eigen::VectorXd& q_full, const Vector7& effort,
                                               double dt) {
  const Vector7 residual = effort - model_.armGravity(q_full);
  if (!initialized_) {
    raw_filtered_ = residual;
    initialized_ = true;
  } else {
    const double alpha = 1.0 - std::exp(-2.0 * M_PI * cutoff_hz_ * std::max(dt, 0.0));
    raw_filtered_ += alpha * (residual - raw_filtered_);
  }
  value_ = raw_filtered_ - bias_;
  return value_;
}

void ExternalTorqueEstimator::reset() {
  initialized_ = false;
  raw_filtered_.setZero();
  value_ = -bias_;
}

void ExternalTorqueEstimator::captureBias() {
  bias_ = raw_filtered_;
  value_.setZero();
}

void ExternalTorqueEstimator::clearBias() {
  bias_.setZero();
  value_ = raw_filtered_;
}

}  // namespace g2
