#include "g2/robot/simulated_controller.hpp"

#include <algorithm>
#include <cmath>

namespace g2 {

Vector7 SimulatedG2Controller::minImpedance() {
  return (Vector7() << 50, 50, 50, 60, 30, 30, 30).finished();
}

Vector7 SimulatedG2Controller::maxImpedance() {
  return (Vector7() << 500, 500, 500, 600, 300, 300, 300).finished();
}

Vector7 SimulatedG2Controller::clampImpedance(const Vector7& kp) {
  return kp.cwiseMax(minImpedance()).cwiseMin(maxImpedance());
}

SimulatedG2Controller::SimulatedG2Controller(const RobotModelOptions& model_options, const SimConfig& sim,
                                             const Vector7& kp)
    : model_(std::make_unique<RobotModel>(model_options)), sim_(sim), kp_(clampImpedance(kp)) {
  const Eigen::VectorXd q0 = model_->neutralConfiguration();
  tcp_T_flange_ = model_->relativePose(q0, model_->tcpFrame(), "arm_l_end_link");
}

void SimulatedG2Controller::reset(const Vector7& q, double t) {
  start_ = q;
  goal_ = q;
  t_start_ = t;
  period_ = 0.01;
}

void SimulatedG2Controller::setPayload(double mass, const Eigen::Vector3d& com_in_flange) {
  payload_mass_ = std::max(0.0, mass);
  if (payload_mass_ <= 0.0) {
    model_->clearPayload();
    return;
  }
  model_->setPayload(payload_mass_, tcp_T_flange_ * com_in_flange);
}

void SimulatedG2Controller::servo(const Vector7& target, double control_period, double t) {
  start_ = reference(t);
  goal_ = target;
  t_start_ = t;
  period_ = std::max(control_period, 1e-3);
}

Vector7 SimulatedG2Controller::reference(double t) const {
  const double s = std::clamp((t - t_start_) / period_, 0.0, 1.0);
  return start_ + s * (goal_ - start_);
}

DriveCommand SimulatedG2Controller::driveCommand(double t, const Eigen::VectorXd& q_full) const {
  DriveCommand cmd;
  cmd.position_target = reference(t);
  // Velocity feed-forward of the interpolation (zero once the target is reached).
  cmd.velocity_target = (t - t_start_ < period_) ? Vector7((goal_ - start_) / period_) : Vector7::Zero();
  cmd.stiffness = mode_ == ControlMode::kJointPosition ? sim_.position_mode_kp : kp_;
  cmd.damping = sim_.joint_damping;
  if (mode_ == ControlMode::kJointPosition) {
    // Stiffer position mode: scale the damping with sqrt(stiffness ratio).
    for (int i = 0; i < kArmDof; ++i) {
      cmd.damping[i] *= std::sqrt(cmd.stiffness[i] / std::max(kp_[i], 1.0));
    }
  }
  cmd.effort_feedforward = model_->armGravity(q_full);
  return cmd;
}

Vector7 SimulatedG2Controller::emulatedEffort(const DriveCommand& cmd, const Vector7& q, const Vector7& dq) {
  return cmd.stiffness.cwiseProduct(cmd.position_target - q) +
         cmd.damping.cwiseProduct(cmd.velocity_target - dq) + cmd.effort_feedforward;
}

}  // namespace g2
