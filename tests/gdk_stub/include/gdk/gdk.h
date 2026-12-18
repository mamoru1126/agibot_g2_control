// Minimal stand-in for the AgiBot GDK 4.2.5 C++ header, written from the public API reference
// (support.agibot.com). It is used ONLY to compile-check src/robot/gdk_robot.cpp in CI where the
// real GDK is not available. Never link a robot application against it.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace agibot {
namespace gdk {

enum class GDKRes {
  kSuccess = 0,
  kInvalidInput,
  kInvalidOutput,
  kTimeout,
  kNotInitialized,
  kAlreadyInitialized,
  kInternalError,
  kRuntimeError,
};

GDKRes GDKInit();
GDKRes GDKRelease();

struct JointState {
  std::string name{};
  uint32_t mode{};
  double position{};
  double velocity{};
  double effort{};
  double motor_position{};
  double motor_velocity{};
  double motor_current{};
  uint32_t error_code{};
};

struct JointStates {
  size_t nums{};
  std::vector<JointState> states{};
  uint64_t timestamp{};
};

struct JointLimit {
  double min{};
  double max{};
};

struct Impedance {
  double kp{};
  double ki{};
  double kv{};
};

struct ArmPayload {
  double mass{};
  std::array<double, 3> center_of_mass{};
  std::array<double, 9> inertia{};
};

struct PayloadInfo {
  ArmPayload left_arm{};
  ArmPayload right_arm{};
};

struct MotorState {
  uint32_t id{};
  bool enable{};
  double position{};
  double velocity{};
  double effort{};
  double current{};
  double voltage{};
  double temperature{};
  uint32_t status{};
  uint32_t err_code{};
};

struct EndState {
  bool controlled{};
  uint32_t type{};
  std::vector<std::string> names{};
  std::vector<MotorState> end_states{};
};

struct DualEndState {
  EndState left_end_state{};
  EndState right_end_state{};
};

struct WholeBodyStatus {
  uint32_t right_arm_error{};
  uint32_t left_arm_error{};
  bool right_arm_control{};
  bool left_arm_control{};
  bool right_arm_estop{};
  bool left_arm_estop{};
  uint32_t right_end_error{};
  uint32_t left_end_error{};
  std::string right_end_model{};
  std::string left_end_model{};
  uint32_t waist_error{};
  uint32_t lift_error{};
  uint32_t neck_error{};
  uint32_t chassis_error{};
  uint64_t timestamp{};
};

class Robot {
 public:
  Robot();
  GDKRes GetJointStates(JointStates& joint_states);
  GDKRes GetJointLimits(std::unordered_map<std::string, JointLimit>& joint_limits);
  GDKRes GetEndState(DualEndState& end_state);
  GDKRes GetWholeBodyStatus(WholeBodyStatus& whole_body_status);
  GDKRes SetControlMode(uint8_t control_mode);
  GDKRes SetJointImpedance(const std::vector<Impedance>& impedances, int control_group);
  GDKRes SetPayload(const PayloadInfo& payload);
  GDKRes MoveArmJointServo(const std::vector<double>& positions, double control_period, int control_group,
                           bool enable_low_latency = false);
  GDKRes MoveEndEffectorJoint(const std::vector<double>& positions, const std::vector<double>& velocities,
                              const std::string& group);
};

enum class CameraType {
  kHeadBackFisheye,
  kHeadLeftFisheye,
  kHeadRightFisheye,
  kHeadStereoLeft,
  kHeadStereoRight,
  kHandLeftColor,
  kHandRightColor,
  kHeadColor,
  kHeadDepth,
  kHandLeftDepth,
  kHandRightDepth,
};

// The real layout is not documented; the stub exposes data()/size().
class DataView {
 public:
  const uint8_t* data() const { return data_.data(); }
  size_t size() const { return data_.size(); }

 private:
  std::vector<uint8_t> data_;
};

struct Image {
  uint32_t width{0};
  uint32_t height{0};
  enum class Encoding : uint8_t { UNCOMPRESSED, JPEG, PNG } encoding{Encoding::UNCOMPRESSED};
  enum class ColorFormat : uint8_t {
    RGB, BGR, RGBA, BGRA, YUV420, YUV422, YUV444, NV12, NV21, GRAY8, GRAY16,
    BAYER_RGGB, BAYER_BGGR, BAYER_GBRG, BAYER_GRBG, RS2_FORMAT_Z16
  } color_format{ColorFormat::RGB};
  uint8_t bit_depth{8};
  DataView data_view{};
  uint64_t timestamp_ns{0};
};

struct CameraIntrinsic {
  std::vector<double> intrinsic{};
  std::vector<double> distortion{};
  std::vector<double> high_intrinsic{};
  std::vector<double> high_distortion{};
};

class Camera {
 public:
  Camera();
  explicit Camera(const std::vector<CameraType>& camera_types);
  GDKRes GetLatestImage(const CameraType& camera_type, const float timeout_ms, std::shared_ptr<Image>& image);
  GDKRes GetNearestImage(const CameraType& camera_type, const uint64_t timestamp_ns, const float timeout_ms,
                         std::shared_ptr<Image>& image);
  GDKRes GetCameraIntrinsic(const CameraType& camera_type, CameraIntrinsic& intrinsic);
};

struct Vector3 {
  double x{};
  double y{};
  double z{};
};

struct Quaternion {
  double x{};
  double y{};
  double z{};
  double w{1.0};
};

struct Transform {
  Vector3 translation{};
  Quaternion rotation{};
};

enum class SensorExtrinsicType {
  kUnknown = 0,
  kHeadLeftStereoToHeadRightStereo,
  kLeftHandDepthToLeftHandColor,
  kRightHandDepthToRightHandColor,
  kHeadDepthToHeadColor,
  kHeadLeftStereoToHeadLink3,
  kHeadRightStereoToHeadLink3,
  kHeadLeftFisheyeToHeadLink3,
  kHeadRightFisheyeToHeadLink3,
  kHeadBackFisheyeToHeadLink3,
  kChassisFrontLidarToBaseLink,
  kChassisBackLidarToBaseLink,
  kChassisBackLidarToChassisFrontLidar,
  kChassisMid360ImuToChassisMid360Lidar,
  kChassisImuToBaseLink,
  kLeftHandRGBDToArmLEndLink,
  kRightHandRGBDToArmREndLink,
  kHeadRGBDToHeadLink3,
};

class TF {
 public:
  TF();
  GDKRes GetTfFromSensor(const SensorExtrinsicType& type, Transform& transform);
};

}  // namespace gdk
}  // namespace agibot
