#include "g2/robot/robot_interface.hpp"

namespace g2 {
namespace {

template <typename Names, typename Getter>
Vector7 collect(const RobotState& s, const Names& names, Getter get) {
  Vector7 out = Vector7::Zero();
  for (int i = 0; i < kArmDof; ++i) {
    const auto it = s.joints.find(names[static_cast<size_t>(i)]);
    if (it != s.joints.end()) out[i] = get(it->second);
  }
  return out;
}

template <typename Names>
bool hasAll(const RobotState& s, const Names& names) {
  for (const auto& n : names) {
    if (!s.hasJoint(n)) return false;
  }
  return true;
}

}  // namespace

const char* cameraName(CameraId id) {
  switch (id) {
    case CameraId::kHead:
      return "head";
    case CameraId::kHandLeft:
      return "hand_left";
  }
  return "?";
}

bool RobotState::hasLeftArm() const { return hasAll(*this, leftArmJointNames()); }
bool RobotState::hasRightArm() const { return hasAll(*this, rightArmJointNames()); }

Vector7 RobotState::leftArmPosition() const {
  return collect(*this, leftArmJointNames(), [](const JointReading& j) { return j.position; });
}

Vector7 RobotState::leftArmVelocity() const {
  return collect(*this, leftArmJointNames(), [](const JointReading& j) { return j.velocity; });
}

Vector7 RobotState::leftArmEffort() const {
  return collect(*this, leftArmJointNames(), [](const JointReading& j) { return j.effort; });
}

Vector7 RobotState::rightArmPosition() const {
  return collect(*this, rightArmJointNames(), [](const JointReading& j) { return j.position; });
}

std::map<std::string, double> RobotState::positions() const {
  std::map<std::string, double> out;
  for (const auto& [name, j] : joints) out[name] = j.position;
  return out;
}

}  // namespace g2
