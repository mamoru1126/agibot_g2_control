// Streams joint trajectories to the robot at the servo rate and supervises them.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/external_torque.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/safety_monitor.hpp"
#include "g2/core/trajectory.hpp"
#include "g2/robot/robot_interface.hpp"

#include <string>

namespace g2 {

struct ExecResult {
  bool ok = true;
  std::string error;
  static ExecResult failure(std::string message) { return ExecResult{false, std::move(message)}; }
};

struct MotionOptions {
  bool contact_allowed = false;  // disable the unexpected-contact check (e.g. placing on the rack)
  bool settle = true;            // wait at the goal until the arm has converged
};

class MotionExecutor {
 public:
  MotionExecutor(RobotInterface& robot, const RobotModel& model, const AppConfig& config);

  // Reads the current state and starts holding the current position.
  bool initialize(std::string* error);

  ExecResult execute(const SampledTrajectory& trajectory, const MotionOptions& options = {});
  // Keeps streaming the last command for `duration` seconds.
  ExecResult hold(double duration, bool contact_allowed = false);
  // Streams the last command until the arm is within `tolerance` of it (or `timeout` expires).
  ExecResult settle(double tolerance, double timeout, bool contact_allowed = false);
  // Stops at the measured position (used after an error).
  void stop();

  bool refreshState();
  const RobotState& state() const { return state_; }
  Eigen::VectorXd modelConfiguration() const;  // full model configuration from the latest state
  Vector7 armPosition() const { return state_.leftArmPosition(); }
  const Vector7& lastCommand() const { return last_command_; }
  double servoPeriod() const { return dt_; }
  ExternalTorqueEstimator& torqueEstimator() { return torque_; }
  SafetyMonitor& safety() { return safety_; }

 private:
  // One servo cycle: send `command`, wait for the next tick, read and check the state.
  ExecResult cycle(const Vector7& command, bool contact_allowed);

  RobotInterface& robot_;
  const RobotModel& model_;
  const AppConfig& config_;
  SafetyMonitor safety_;
  ExternalTorqueEstimator torque_;
  RobotState state_;
  Vector7 last_command_ = Vector7::Zero();
  double dt_ = 0.01;
  double next_tick_ = 0.0;
};

}  // namespace g2
