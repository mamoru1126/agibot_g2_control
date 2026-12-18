// Checks applied to every servo command and every measured state while the arm moves.
#pragma once

#include "g2/core/types.hpp"

#include <optional>
#include <string>

namespace g2 {

struct SafetyLimits {
  Vector7 lower = Vector7::Constant(-3.0);
  Vector7 upper = Vector7::Constant(3.0);
  double max_command_step = 0.02;     // [rad] per servo cycle
  double max_tracking_error = 0.25;   // [rad] command vs measured
  double contact_torque_threshold = 6.0;  // [N m] external torque (unexpected contact)
};

class SafetyMonitor {
 public:
  explicit SafetyMonitor(SafetyLimits limits);

  // Returns an error message if the command must not be sent.
  std::optional<std::string> checkCommand(const Vector7& command, const Vector7& previous_command) const;
  // Returns an error message if the motion must be stopped.
  std::optional<std::string> checkState(const Vector7& measured, const Vector7& command,
                                        const Vector7& external_torque, bool contact_allowed) const;

  const SafetyLimits& limits() const { return limits_; }
  void setLimits(const SafetyLimits& limits) { limits_ = limits; }

 private:
  SafetyLimits limits_;
};

}  // namespace g2
