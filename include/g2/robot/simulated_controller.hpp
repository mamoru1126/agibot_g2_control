// Emulation of the G2 arm controller for the simulators.
//
// On the real robot the application streams joint targets (MoveArmJointServo) and the G2
// controller tracks them in joint impedance mode with its own gravity compensation. The simulators
// reproduce that contract: the application never sends torque. This class turns the servo stream
// into a physics-engine joint drive command
//     tau = Kp (q_ref - q) - Kd dq + g(q)
// where q_ref is the servo target interpolated over the control period, Kp the impedance gains
// set through setJointImpedance (clamped to the GDK ranges) and g(q) the Pinocchio gravity torque
// of the arm including the payload set through setPayload. The PD part is applied by the physics
// engine's implicit joint drive (PhysX / mock integrator), g(q) as an effort feed-forward.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/types.hpp"

#include <memory>

namespace g2 {

struct DriveCommand {
  Vector7 position_target = Vector7::Zero();
  Vector7 velocity_target = Vector7::Zero();
  Vector7 stiffness = Vector7::Zero();  // [N m/rad]
  Vector7 damping = Vector7::Zero();    // [N m s/rad]
  Vector7 effort_feedforward = Vector7::Zero();  // [N m]
};

class SimulatedG2Controller {
 public:
  SimulatedG2Controller(const RobotModelOptions& model_options, const SimConfig& sim, const Vector7& kp);

  // Kp limits of GDK 4.2.5 joint impedance mode.
  static Vector7 minImpedance();
  static Vector7 maxImpedance();
  static Vector7 clampImpedance(const Vector7& kp);

  void reset(const Vector7& q, double t);
  void setControlMode(ControlMode mode) { mode_ = mode; }
  ControlMode controlMode() const { return mode_; }
  void setJointImpedance(const Vector7& kp) { kp_ = clampImpedance(kp); }
  const Vector7& jointImpedance() const { return kp_; }
  // Payload in the flange (arm_l_end_link) frame, as GDK SetPayload.
  void setPayload(double mass, const Eigen::Vector3d& com_in_flange);
  double payloadMass() const { return payload_mass_; }

  void servo(const Vector7& target, double control_period, double t);
  Vector7 reference(double t) const;
  const Vector7& lastTarget() const { return goal_; }

  // q_full: configuration of the controller's model (waist, head and arm) measured now.
  DriveCommand driveCommand(double t, const Eigen::VectorXd& q_full) const;
  // What the G2 joint torque sensors would report for this drive command.
  static Vector7 emulatedEffort(const DriveCommand& cmd, const Vector7& q, const Vector7& dq);

  RobotModel& model() { return *model_; }
  const RobotModel& model() const { return *model_; }

 private:
  std::unique_ptr<RobotModel> model_;
  SimConfig sim_;
  ControlMode mode_ = ControlMode::kJointImpedance;
  Vector7 kp_;
  Vector7 start_ = Vector7::Zero();
  Vector7 goal_ = Vector7::Zero();
  double t_start_ = 0.0;
  double period_ = 0.01;
  double payload_mass_ = 0.0;
  Pose tcp_T_flange_ = Pose::Identity();
};

}  // namespace g2
