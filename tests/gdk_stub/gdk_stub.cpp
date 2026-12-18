// No-op implementation of the GDK stub header (CI compile check only).
#include "gdk/gdk.h"

namespace agibot {
namespace gdk {

GDKRes GDKInit() { return GDKRes::kNotInitialized; }
GDKRes GDKRelease() { return GDKRes::kSuccess; }

Robot::Robot() = default;
GDKRes Robot::GetJointStates(JointStates&) { return GDKRes::kNotInitialized; }
GDKRes Robot::GetJointLimits(std::unordered_map<std::string, JointLimit>&) { return GDKRes::kNotInitialized; }
GDKRes Robot::GetEndState(DualEndState&) { return GDKRes::kNotInitialized; }
GDKRes Robot::GetWholeBodyStatus(WholeBodyStatus&) { return GDKRes::kNotInitialized; }
GDKRes Robot::SetControlMode(uint8_t) { return GDKRes::kNotInitialized; }
GDKRes Robot::SetJointImpedance(const std::vector<Impedance>&, int) { return GDKRes::kNotInitialized; }
GDKRes Robot::SetPayload(const PayloadInfo&) { return GDKRes::kNotInitialized; }
GDKRes Robot::MoveArmJointServo(const std::vector<double>&, double, int, bool) { return GDKRes::kNotInitialized; }
GDKRes Robot::MoveEndEffectorJoint(const std::vector<double>&, const std::vector<double>&, const std::string&) {
  return GDKRes::kNotInitialized;
}

Camera::Camera() = default;
Camera::Camera(const std::vector<CameraType>&) {}
GDKRes Camera::GetLatestImage(const CameraType&, const float, std::shared_ptr<Image>&) {
  return GDKRes::kNotInitialized;
}
GDKRes Camera::GetNearestImage(const CameraType&, const uint64_t, const float, std::shared_ptr<Image>&) {
  return GDKRes::kNotInitialized;
}
GDKRes Camera::GetCameraIntrinsic(const CameraType&, CameraIntrinsic&) { return GDKRes::kNotInitialized; }

TF::TF() = default;
GDKRes TF::GetTfFromSensor(const SensorExtrinsicType&, Transform&) { return GDKRes::kNotInitialized; }

}  // namespace gdk
}  // namespace agibot
