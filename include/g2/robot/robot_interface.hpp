// Robot abstraction shared by the real robot (GDK 4.2.5), Isaac Sim and the in-process mock.
//
// The interface mirrors what GDK 4.2.5 offers for the arm: joint position / impedance control
// modes, joint impedance gains, payload, a 100 Hz joint servo stream and gripper position commands.
// There is deliberately no torque command: GDK 4.2.5 has none, and the simulators follow the same
// contract (gravity compensation happens inside the robot / simulated controller).
#pragma once

#include "g2/core/types.hpp"
#include "g2/perception/camera.hpp"

#include <map>
#include <optional>
#include <string>
#include <utility>

namespace g2 {

enum class CameraId { kHead, kHandLeft };
const char* cameraName(CameraId id);

struct JointReading {
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;  // joint torque sensor [N m]
};

struct RobotState {
  double stamp = 0.0;
  std::map<std::string, JointReading> joints;

  bool hasJoint(const std::string& name) const { return joints.count(name) > 0; }
  bool hasLeftArm() const;
  Vector7 leftArmPosition() const;
  Vector7 leftArmVelocity() const;
  Vector7 leftArmEffort() const;
  bool hasRightArm() const;
  Vector7 rightArmPosition() const;
  std::map<std::string, double> positions() const;
};

struct GripperState {
  double position = 0.0;  // GDK units (-0.785 open .. 0 closed)
  double velocity = 0.0;
  double effort = 0.0;
  bool valid = false;
};

struct RobotHealth {
  bool ok = true;
  std::string message;
};

struct CameraMount {
  std::string parent_frame;                 // URDF link the camera is attached to
  Pose parent_T_optical = Pose::Identity();  // colour optical frame (OpenCV convention)
};

class RobotInterface {
 public:
  virtual ~RobotInterface() = default;

  virtual std::string name() const = 0;
  virtual bool connect(std::string* error) = 0;
  virtual void disconnect() {}

  virtual bool readState(RobotState& state) = 0;
  virtual bool readGripper(GripperState& state) = 0;
  virtual RobotHealth health() = 0;
  // Left-arm joint limits reported by the robot (nullopt: use the URDF limits).
  virtual std::optional<std::pair<Vector7, Vector7>> leftArmLimits() { return std::nullopt; }

  virtual bool setControlMode(ControlMode mode) = 0;
  virtual bool setJointImpedance(const Vector7& kp) = 0;
  // Payload in the left hand: mass [kg], centre of mass in the flange (arm_l_end_link) frame.
  virtual bool setPayload(double mass, const Eigen::Vector3d& com_in_flange) = 0;

  // Left-arm joint target, streamed at the servo rate (GDK MoveArmJointServo semantics: the robot
  // interpolates to the target over `control_period`).
  virtual bool servoLeftArm(const Vector7& q, double control_period) = 0;
  // Gripper target in GDK units (-0.785 open .. 0 closed).
  virtual bool commandGripper(double position, double velocity) = 0;

  // Colour image + depth registered to it.
  virtual bool captureRgbd(CameraId camera, RgbdFrame& frame, double timeout) = 0;
  virtual CameraMount cameraMount(CameraId camera) const = 0;

  // Clock used for streaming (simulation time for the simulators) [s].
  virtual double now() = 0;
  // Blocks until now() >= t. Returns false if the clock stopped advancing.
  virtual bool sleepUntil(double t) = 0;
};

}  // namespace g2
