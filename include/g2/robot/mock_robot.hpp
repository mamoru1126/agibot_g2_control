// In-process simulated G2 (no external simulator): Pinocchio forward dynamics of the left arm driven
// by the SimulatedG2Controller (same contract as the real robot: joint targets in, no torque),
// a kinematic gripper/bun model and a ray-cast RGB-D renderer. Time advances only inside
// sleepUntil(), so runs are deterministic and faster than real time.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/gripper_mapping.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/self_collision.hpp"
#include "g2/robot/robot_interface.hpp"
#include "g2/robot/scene.hpp"
#include "g2/robot/simulated_controller.hpp"

#include <memory>
#include <random>
#include <string>
#include <vector>

namespace g2 {

struct MockRobotOptions {
  Eigen::Vector2d bun_offset = Eigen::Vector2d::Zero();  // true bun position = scene.bun_xy + offset
  double fault_time = -1.0;      // > 0: report a robot error from this simulation time on
  double effort_noise = 0.0;     // [N m]
  bool check_collisions = true;
};

struct CollisionEvent {
  double time = 0.0;
  std::string part;
  std::string obstacle;
  Eigen::Vector3d point = Eigen::Vector3d::Zero();
};

class MockRobot : public RobotInterface {
 public:
  MockRobot(const AppConfig& config, MockRobotOptions options = {});
  ~MockRobot() override;

  std::string name() const override { return "mock"; }
  bool connect(std::string* error) override;
  bool readState(RobotState& state) override;
  bool readGripper(GripperState& state) override;
  RobotHealth health() override;
  bool setControlMode(ControlMode mode) override;
  bool setJointImpedance(const Vector7& kp) override;
  bool setPayload(double mass, const Eigen::Vector3d& com_in_flange) override;
  bool servoLeftArm(const Vector7& q, double control_period) override;
  bool commandGripper(double position, double velocity) override;
  bool captureRgbd(CameraId camera, RgbdFrame& frame, double timeout) override;
  CameraMount cameraMount(CameraId camera) const override;
  double now() override { return t_; }
  bool sleepUntil(double t) override;

  // ---- inspection (tests)
  const BunGeometry& bun() const { return bun_; }
  bool bunAttached() const { return attached_; }
  bool bunOnRack(double tolerance = 0.004) const;
  const std::vector<CollisionEvent>& collisions() const { return collisions_; }
  Vector7 armPosition() const { return q_; }
  Pose tcpPose() const;
  double payloadMassSetByApp() const { return controller_->payloadMass(); }
  int servoCommands() const { return servo_count_; }
  const Scene& scene() const { return scene_; }

 private:
  void step(double dt);
  Eigen::VectorXd controllerConfiguration() const;
  void checkCollisions();
  void addCollision(const std::string& part, const std::string& obstacle, const Eigen::Vector3d& p);

  AppConfig config_;
  MockRobotOptions options_;
  GripperMapping mapping_;
  Scene scene_;
  std::unique_ptr<RobotModel> plant_;
  std::unique_ptr<SelfCollisionModel> self_;  // same self-collision geometry as the planner
  std::unique_ptr<SimulatedG2Controller> controller_;
  std::map<std::string, double> fixed_joints_;  // waist, head, right arm
  Eigen::VectorXd plant_q_;
  Eigen::VectorXd ctrl_q_;
  Vector7 q_ = Vector7::Zero();
  Vector7 v_ = Vector7::Zero();
  Vector7 effort_ = Vector7::Zero();
  double t_ = 0.0;
  double dt_ = 0.001;
  long steps_ = 0;
  bool connected_ = false;
  int servo_count_ = 0;

  double gripper_pos_ = 0.0;
  double gripper_cmd_ = 0.0;
  double gripper_speed_ = 1.0;
  double gripper_vel_ = 0.0;

  BunGeometry bun_;
  bool attached_ = false;
  double attached_width_ = 0.0;
  Eigen::Vector3d tcp_bun_bottom_ = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> tcp_bun_points_;

  std::vector<CollisionEvent> collisions_;
  std::mt19937 rng_;
};

}  // namespace g2
