// Real-robot backend: AgiBot GDK 4.2.5 (C++ API, hybrid deployment on the development PC).
//
//   - joint impedance mode (SetControlMode(3)) + SetJointImpedance (kp only)
//   - MoveArmJointServo at the servo rate (left arm, right arm held at its initial position)
//   - MoveEndEffectorJoint("left_tool") for the OmniPicker
//   - SetPayload while carrying the bun
//   - head / left-hand RGB-D images (hand depth requires the GDK develop mode) and the calibrated
//     camera extrinsics from the TF module
//
// GDK has no joint torque command; gravity compensation is done by the robot controller.
#pragma once

#include "g2/core/config.hpp"
#include "g2/robot/robot_interface.hpp"

#include <memory>

namespace g2 {

class GdkRobot : public RobotInterface {
 public:
  explicit GdkRobot(const AppConfig& config);
  ~GdkRobot() override;

  std::string name() const override { return "gdk"; }
  bool connect(std::string* error) override;
  void disconnect() override;
  bool readState(RobotState& state) override;
  bool readGripper(GripperState& state) override;
  RobotHealth health() override;
  std::optional<std::pair<Vector7, Vector7>> leftArmLimits() override;
  bool setControlMode(ControlMode mode) override;
  bool setJointImpedance(const Vector7& kp) override;
  bool setPayload(double mass, const Eigen::Vector3d& com_in_flange) override;
  bool servoLeftArm(const Vector7& q, double control_period) override;
  bool commandGripper(double position, double velocity) override;
  bool captureRgbd(CameraId camera, RgbdFrame& frame, double timeout) override;
  CameraMount cameraMount(CameraId camera) const override;
  double now() override;
  bool sleepUntil(double t) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace g2
