#include "g2/core/safety_monitor.hpp"

#include <cmath>
#include <sstream>

namespace g2 {

SafetyMonitor::SafetyMonitor(SafetyLimits limits) : limits_(limits) {}

std::optional<std::string> SafetyMonitor::checkCommand(const Vector7& command,
                                                       const Vector7& previous_command) const {
  for (int i = 0; i < kArmDof; ++i) {
    if (!std::isfinite(command[i])) {
      std::ostringstream os;
      os << "joint " << i + 1 << ": command is not finite";
      return os.str();
    }
    if (command[i] < limits_.lower[i] - 1e-6 || command[i] > limits_.upper[i] + 1e-6) {
      std::ostringstream os;
      os << "joint " << i + 1 << ": command " << command[i] << " rad outside [" << limits_.lower[i] << ", "
         << limits_.upper[i] << "]";
      return os.str();
    }
  }
  const double step = (command - previous_command).cwiseAbs().maxCoeff();
  if (step > limits_.max_command_step + 1e-9) {
    std::ostringstream os;
    os << "command step " << step << " rad exceeds " << limits_.max_command_step << " rad";
    return os.str();
  }
  return std::nullopt;
}

std::optional<std::string> SafetyMonitor::checkState(const Vector7& measured, const Vector7& command,
                                                     const Vector7& external_torque, bool contact_allowed) const {
  const Vector7 err = (measured - command).cwiseAbs();
  int idx = 0;
  if (err.maxCoeff(&idx) > limits_.max_tracking_error) {
    std::ostringstream os;
    os << "tracking error " << err[idx] << " rad on joint " << idx + 1 << " (limit " << limits_.max_tracking_error
       << ")";
    return os.str();
  }
  if (!contact_allowed) {
    const Vector7 tau = external_torque.cwiseAbs();
    if (tau.maxCoeff(&idx) > limits_.contact_torque_threshold) {
      std::ostringstream os;
      os << "unexpected contact: external torque " << tau[idx] << " N m on joint " << idx + 1 << " (limit "
         << limits_.contact_torque_threshold << ")";
      return os.str();
    }
  }
  return std::nullopt;
}

}  // namespace g2
