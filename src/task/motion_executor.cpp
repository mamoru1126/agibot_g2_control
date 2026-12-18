#include "g2/task/motion_executor.hpp"

#include "g2/core/logging.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace g2 {
namespace {

SafetyLimits makeLimits(const RobotModel& model, const AppConfig& config) {
  SafetyLimits limits;
  limits.lower = model.armLowerLimits();
  limits.upper = model.armUpperLimits();
  const double dt = 1.0 / config.robot.servo_rate_hz;
  limits.max_command_step = 1.5 * config.robot.max_joint_velocity * dt + 1e-4;
  limits.max_tracking_error = config.robot.max_tracking_error;
  limits.contact_torque_threshold = config.task.contact_torque_threshold;
  return limits;
}

}  // namespace

MotionExecutor::MotionExecutor(RobotInterface& robot, const RobotModel& model, const AppConfig& config)
    : robot_(robot),
      model_(model),
      config_(config),
      safety_(makeLimits(model, config)),
      torque_(model, 5.0),
      dt_(1.0 / config.robot.servo_rate_hz) {}

bool MotionExecutor::refreshState() {
  RobotState s;
  if (!robot_.readState(s) || !s.hasLeftArm()) return false;
  for (const auto& name : model_.jointNames()) {
    const auto it = s.joints.find(name);
    if (it == s.joints.end() || !std::isfinite(it->second.position) || !std::isfinite(it->second.velocity)) {
      return false;
    }
  }
  state_ = std::move(s);
  return true;
}

Eigen::VectorXd MotionExecutor::modelConfiguration() const {
  Eigen::VectorXd q = model_.neutralConfiguration();
  model_.setNamed(q, state_.positions());
  return q;
}

bool MotionExecutor::initialize(std::string* error) {
  if (!refreshState()) {
    if (error) *error = "required model joint states are not available";
    return false;
  }
  safety_.setLimits(makeLimits(model_, config_));
  last_command_ = state_.leftArmPosition();
  torque_.reset();
  torque_.update(modelConfiguration(), state_.leftArmEffort(), 0.0);
  next_tick_ = robot_.now();
  return true;
}

ExecResult MotionExecutor::cycle(const Vector7& command, bool contact_allowed) {
  if (auto err = safety_.checkCommand(command, last_command_)) {
    return ExecResult::failure("command rejected: " + *err);
  }
  if (!robot_.servoLeftArm(command, config_.robot.servo_control_period)) {
    return ExecResult::failure("servo command failed");
  }
  last_command_ = command;
  next_tick_ = std::max(next_tick_ + dt_, robot_.now());
  if (!robot_.sleepUntil(next_tick_)) return ExecResult::failure("robot clock stopped (simulation paused?)");
  if (!refreshState()) return ExecResult::failure("lost the joint states");

  const RobotHealth health = robot_.health();
  if (!health.ok) return ExecResult::failure("robot error: " + health.message);
  const Vector7& tau = torque_.update(modelConfiguration(), state_.leftArmEffort(), dt_);
  if (auto err = safety_.checkState(state_.leftArmPosition(), command, tau, contact_allowed)) {
    return ExecResult::failure(*err);
  }
  return {};
}

ExecResult MotionExecutor::execute(const SampledTrajectory& trajectory, const MotionOptions& options) {
  if (trajectory.empty()) return {};
  if (std::abs(trajectory.dt - dt_) > 1e-9) {
    return ExecResult::failure("trajectory sampled at a different rate than the servo loop");
  }
  if ((trajectory.points.front() - last_command_).cwiseAbs().maxCoeff() > safety_.limits().max_command_step) {
    std::ostringstream os;
    os << "trajectory does not start at the current command (offset "
       << (trajectory.points.front() - last_command_).cwiseAbs().maxCoeff() << " rad)";
    return ExecResult::failure(os.str());
  }
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    ExecResult r = cycle(trajectory.points[i], options.contact_allowed);
    if (!r.ok) {
      stop();
      return r;
    }
  }
  if (options.settle) return settle(config_.robot.settle_tolerance, config_.robot.settle_timeout, options.contact_allowed);
  return {};
}

ExecResult MotionExecutor::hold(double duration, bool contact_allowed) {
  const int cycles = std::max(1, static_cast<int>(std::ceil(duration / dt_)));
  for (int i = 0; i < cycles; ++i) {
    ExecResult r = cycle(last_command_, contact_allowed);
    if (!r.ok) {
      stop();
      return r;
    }
  }
  return {};
}

ExecResult MotionExecutor::settle(double tolerance, double timeout, bool contact_allowed) {
  const int cycles = std::max(1, static_cast<int>(std::ceil(timeout / dt_)));
  for (int i = 0; i < cycles; ++i) {
    const double err = (state_.leftArmPosition() - last_command_).cwiseAbs().maxCoeff();
    const double speed = state_.leftArmVelocity().cwiseAbs().maxCoeff();
    if (err < tolerance && speed < 0.02) return {};
    ExecResult r = cycle(last_command_, contact_allowed);
    if (!r.ok) {
      stop();
      return r;
    }
  }
  G2_WARN("目標姿勢への収束が遅れています (誤差 " << (state_.leftArmPosition() - last_command_).cwiseAbs().maxCoeff()
                                                    << " rad)。続行します。");
  return {};
}

void MotionExecutor::stop() {
  if (!refreshState()) return;
  Vector7 hold_q = state_.leftArmPosition();
  // Move the command to the measured position gradually (respecting the step limit).
  const double step = safety_.limits().max_command_step * 0.9;
  for (int i = 0; i < 200; ++i) {
    const Vector7 diff = hold_q - last_command_;
    const double largest = diff.cwiseAbs().maxCoeff();
    const Vector7 next = largest > step ? Vector7(last_command_ + diff * (step / largest)) : hold_q;
    if (!robot_.servoLeftArm(next, config_.robot.servo_control_period)) return;
    last_command_ = next;
    next_tick_ = std::max(next_tick_ + dt_, robot_.now());
    if (!robot_.sleepUntil(next_tick_)) return;
    if (largest <= step) break;
  }
}

}  // namespace g2
