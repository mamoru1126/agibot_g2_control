// Isaac Sim backend (ROS 2). Talks to sim/isaac/run_g2_toaster_scene.py.
//
// Topics (prefix = sim.topic_prefix, default /g2_sim):
//   <prefix>/joint_states                 sensor_msgs/JointState   (Isaac -> app) all joints
//   <prefix>/joint_command                sensor_msgs/JointState   (app -> Isaac) left arm + gripper:
//        position = joint drive target, effort = gravity feed-forward (applied every physics step)
//   <prefix>/joint_gains                  sensor_msgs/JointState   (app -> Isaac, transient local)
//        position = drive stiffness [N m/rad], velocity = drive damping [N m s/rad]
//   <prefix>/{head,hand_left}/{rgb,depth,camera_info}              (Isaac -> app)
//   /clock (use_sim_time)
//
// The application-facing behaviour is the same as the real robot: joint targets in, no torque.
// The SimulatedG2Controller turns them into a PhysX drive target + gravity feed-forward, which is
// what the G2 controller does internally in joint impedance mode.
#pragma once

#include "g2/core/config.hpp"
#include "g2/robot/robot_interface.hpp"
#include "g2/robot/simulated_controller.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace g2 {

class IsaacSimRobot : public RobotInterface {
 public:
  IsaacSimRobot(const AppConfig& config, rclcpp::Node::SharedPtr node);

  std::string name() const override { return "isaac_sim"; }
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
  double now() override;
  bool sleepUntil(double t) override;

 private:
  struct CameraStreams {
    sensor_msgs::msg::Image::ConstSharedPtr rgb;
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
  };

  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr& msg);
  void publishCommand();
  void publishGains();
  void spinOnce(double max_wait);
  Eigen::VectorXd controllerConfiguration() const;
  CameraStreams& streams(CameraId camera);

  AppConfig config_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gains_pub_;
  CameraStreams head_;
  CameraStreams hand_;

  SimulatedG2Controller controller_;
  Eigen::VectorXd ctrl_q_;
  std::map<std::string, JointReading> joints_;
  double joint_stamp_ = -1.0;
  double last_gains_stamp_ = -1.0;
  bool have_command_ = false;
  DriveCommand last_drive_;
  double gripper_target_ = 0.0;  // simulator joint angle
};

}  // namespace g2
