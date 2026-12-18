#include "g2/robot/isaac_sim_robot.hpp"

#include "g2/core/logging.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>

namespace g2 {
namespace {

using SteadyClock = std::chrono::steady_clock;

RobotModelOptions controllerModelOptions(const AppConfig& config) {
  RobotModelOptions o;
  o.urdf_path = config.robot.urdf_path;
  o.tcp_frame = config.robot.tcp_frame;
  o.tcp_parent_frame = config.robot.tcp_parent_frame;
  o.tcp_offset = config.robot.tcp_offset;
  o.keep_joints =
      config.robot.model_joints.empty() ? RobotModel::defaultKeepJoints() : config.robot.model_joints;
  for (const auto& name : RobotModel::defaultKeepJoints()) {
    if (std::find(o.keep_joints.begin(), o.keep_joints.end(), name) == o.keep_joints.end()) {
      o.keep_joints.push_back(name);
    }
  }
  o.lock_values = config.scene.initial_joints;
  return o;
}

double stampSeconds(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

cv::Mat toBgr(const sensor_msgs::msg::Image& img) {
  const int h = static_cast<int>(img.height);
  const int w = static_cast<int>(img.width);
  const auto wrap = [&](int type) {
    return cv::Mat(h, w, type, const_cast<uint8_t*>(img.data.data()), static_cast<size_t>(img.step));
  };
  cv::Mat out;
  if (img.encoding == "rgb8") {
    cv::cvtColor(wrap(CV_8UC3), out, cv::COLOR_RGB2BGR);
  } else if (img.encoding == "bgr8") {
    out = wrap(CV_8UC3).clone();
  } else if (img.encoding == "rgba8") {
    cv::cvtColor(wrap(CV_8UC4), out, cv::COLOR_RGBA2BGR);
  } else if (img.encoding == "bgra8") {
    cv::cvtColor(wrap(CV_8UC4), out, cv::COLOR_BGRA2BGR);
  } else if (img.encoding == "mono8") {
    cv::cvtColor(wrap(CV_8UC1), out, cv::COLOR_GRAY2BGR);
  }
  return out;
}

cv::Mat toDepthMeters(const sensor_msgs::msg::Image& img, double scale_u16, double max_depth) {
  const int h = static_cast<int>(img.height);
  const int w = static_cast<int>(img.width);
  if (img.encoding == "32FC1") {
    cv::Mat out(h, w, CV_32FC1);
    for (int v = 0; v < h; ++v) {
      std::memcpy(out.ptr<float>(v), img.data.data() + static_cast<size_t>(v) * img.step, sizeof(float) * w);
      float* row = out.ptr<float>(v);
      for (int u = 0; u < w; ++u) {
        if (!std::isfinite(row[u]) || row[u] <= 0.0f || row[u] > max_depth) row[u] = 0.0f;
      }
    }
    return out;
  }
  if (img.encoding == "16UC1" || img.encoding == "mono16") {
    const cv::Mat raw(h, w, CV_16UC1, const_cast<uint8_t*>(img.data.data()), static_cast<size_t>(img.step));
    return depthToMeters(raw, scale_u16, max_depth);
  }
  return {};
}

CameraIntrinsics fromCameraInfo(const sensor_msgs::msg::CameraInfo& info) {
  CameraIntrinsics k;
  k.width = static_cast<int>(info.width);
  k.height = static_cast<int>(info.height);
  k.fx = info.k[0];
  k.fy = info.k[4];
  k.cx = info.k[2];
  k.cy = info.k[5];
  if (info.distortion_model == "plumb_bob" || info.distortion_model == "rational_polynomial") {
    k.distortion.assign(info.d.begin(), info.d.end());
  }
  return k;
}

Pose mountPose(const CameraConfig& c) {
  Pose p = Pose::Identity();
  p.linear() = c.rotation.toRotationMatrix();
  p.translation() = c.translation;
  return p;
}

}  // namespace

IsaacSimRobot::IsaacSimRobot(const AppConfig& config, rclcpp::Node::SharedPtr node)
    : config_(config),
      node_(std::move(node)),
      controller_(controllerModelOptions(config), config.sim, config.robot.impedance_kp) {
  const std::string p = config_.sim.topic_prefix;
  ctrl_q_ = controller_.model().neutralConfiguration();
  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      p + "/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState::ConstSharedPtr& msg) { onJointState(msg); });
  command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(p + "/joint_command", rclcpp::QoS(10));
  gains_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      p + "/joint_gains", rclcpp::QoS(1).reliable().transient_local());

  const auto subscribe = [&](CameraStreams& s, const std::string& name) {
    s.rgb_sub = node_->create_subscription<sensor_msgs::msg::Image>(
        p + "/" + name + "/rgb", rclcpp::SensorDataQoS(),
        [&s](const sensor_msgs::msg::Image::ConstSharedPtr& m) { s.rgb = m; });
    s.depth_sub = node_->create_subscription<sensor_msgs::msg::Image>(
        p + "/" + name + "/depth", rclcpp::SensorDataQoS(),
        [&s](const sensor_msgs::msg::Image::ConstSharedPtr& m) { s.depth = m; });
    s.info_sub = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
        p + "/" + name + "/camera_info", rclcpp::SensorDataQoS(),
        [&s](const sensor_msgs::msg::CameraInfo::ConstSharedPtr& m) { s.info = m; });
  };
  subscribe(head_, "head");
  subscribe(hand_, "hand_left");
  executor_.add_node(node_);
}

void IsaacSimRobot::spinOnce(double max_wait) {
  executor_.spin_once(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(max_wait)));
}

double IsaacSimRobot::now() { return node_->get_clock()->now().seconds(); }

bool IsaacSimRobot::connect(std::string* error) {
  const auto deadline = SteadyClock::now() + std::chrono::seconds(30);
  G2_INFO("Isaac Sim からの関節状態と /clock を待っています (" << config_.sim.topic_prefix << "/joint_states)");
  while (SteadyClock::now() < deadline) {
    spinOnce(0.05);
    bool arm = true;
    for (const auto& n : leftArmJointNames()) arm = arm && joints_.count(n);
    if (arm && now() > 0.0) {
      RobotState s;
      readState(s);
      controller_.reset(s.leftArmPosition(), now());
      const auto it = joints_.find(config_.gripper.sim_joint);
      gripper_target_ = it != joints_.end() ? it->second.position
                                             : config_.gripper.sim_scale * config_.gripper.open_position +
                                                   config_.gripper.sim_offset;
      publishGains();
      publishCommand();
      return true;
    }
  }
  if (error) {
    *error = "Isaac Sim から " + config_.sim.topic_prefix +
             "/joint_states または /clock を受信できません (ランチャーが再生中か確認してください)";
  }
  return false;
}

void IsaacSimRobot::onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
  for (size_t i = 0; i < msg->name.size(); ++i) {
    JointReading& j = joints_[msg->name[i]];
    if (i < msg->position.size()) j.position = msg->position[i];
    if (i < msg->velocity.size()) j.velocity = msg->velocity[i];
  }
  joint_stamp_ = stampSeconds(msg->header.stamp);
  if (have_command_) {
    publishCommand();  // refresh the interpolated target + gravity feed-forward
    // Gains are latched on the simulator side; resend them now and then in case a message was lost.
    if (joint_stamp_ - last_gains_stamp_ > 1.0 || joint_stamp_ < last_gains_stamp_) publishGains();
  }
}

Eigen::VectorXd IsaacSimRobot::controllerConfiguration() const {
  Eigen::VectorXd q = ctrl_q_;
  std::map<std::string, double> pos;
  for (const auto& [name, j] : joints_) pos[name] = j.position;
  controller_.model().setNamed(q, pos);
  return q;
}

void IsaacSimRobot::publishCommand() {
  if (joints_.empty()) return;
  DriveCommand cmd = controller_.driveCommand(now(), controllerConfiguration());
  cmd.velocity_target.setZero();  // Isaac: position target + effort feed-forward only
  last_drive_ = cmd;
  have_command_ = true;
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = node_->get_clock()->now();
  for (int i = 0; i < kArmDof; ++i) {
    msg.name.push_back(leftArmJointNames()[static_cast<size_t>(i)]);
    msg.position.push_back(cmd.position_target[i]);
    msg.effort.push_back(cmd.effort_feedforward[i]);
  }
  msg.name.push_back(config_.gripper.sim_joint);
  msg.position.push_back(gripper_target_);
  msg.effort.push_back(0.0);
  command_pub_->publish(msg);
}

void IsaacSimRobot::publishGains() {
  const DriveCommand cmd = controller_.driveCommand(now(), controllerConfiguration());
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = node_->get_clock()->now();
  for (int i = 0; i < kArmDof; ++i) {
    msg.name.push_back(leftArmJointNames()[static_cast<size_t>(i)]);
    msg.position.push_back(cmd.stiffness[i]);
    msg.velocity.push_back(cmd.damping[i]);
  }
  gains_pub_->publish(msg);
  last_gains_stamp_ = joint_stamp_;
}

bool IsaacSimRobot::readState(RobotState& state) {
  state.stamp = joint_stamp_;
  state.joints = joints_;
  if (!have_command_) return !joints_.empty();
  const Vector7 q = state.leftArmPosition();
  const Vector7 dq = state.leftArmVelocity();
  const Vector7 effort = SimulatedG2Controller::emulatedEffort(last_drive_, q, dq);
  for (int i = 0; i < kArmDof; ++i) state.joints[leftArmJointNames()[static_cast<size_t>(i)]].effort = effort[i];
  return true;
}

bool IsaacSimRobot::readGripper(GripperState& state) {
  const auto it = joints_.find(config_.gripper.sim_joint);
  if (it == joints_.end()) return false;
  state.position = (it->second.position - config_.gripper.sim_offset) / config_.gripper.sim_scale;
  state.velocity = it->second.velocity / config_.gripper.sim_scale;
  state.valid = true;
  return true;
}

RobotHealth IsaacSimRobot::health() {
  RobotHealth h;
  if (joint_stamp_ < 0.0) {
    h.ok = false;
    h.message = "no joint states from Isaac Sim";
  }
  return h;
}

bool IsaacSimRobot::setControlMode(ControlMode mode) {
  controller_.setControlMode(mode);
  publishGains();
  return true;
}

bool IsaacSimRobot::setJointImpedance(const Vector7& kp) {
  controller_.setJointImpedance(kp);
  publishGains();
  return true;
}

bool IsaacSimRobot::setPayload(double mass, const Eigen::Vector3d& com_in_flange) {
  controller_.setPayload(mass, com_in_flange);
  return true;
}

bool IsaacSimRobot::servoLeftArm(const Vector7& q, double control_period) {
  controller_.servo(q, control_period, now());
  publishCommand();
  return true;
}

bool IsaacSimRobot::commandGripper(double position, double /*velocity*/) {
  gripper_target_ = config_.gripper.sim_scale * position + config_.gripper.sim_offset;
  publishCommand();
  return true;
}

IsaacSimRobot::CameraStreams& IsaacSimRobot::streams(CameraId camera) {
  return camera == CameraId::kHead ? head_ : hand_;
}

CameraMount IsaacSimRobot::cameraMount(CameraId camera) const {
  const CameraConfig& c = camera == CameraId::kHead ? config_.head_camera : config_.hand_camera;
  return CameraMount{c.parent_frame, mountPose(c)};
}

bool IsaacSimRobot::captureRgbd(CameraId camera, RgbdFrame& frame, double timeout) {
  CameraStreams& s = streams(camera);
  const CameraConfig& c = camera == CameraId::kHead ? config_.head_camera : config_.hand_camera;
  const double requested = now();
  const auto deadline = SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
                                                 std::chrono::duration<double>(std::max(timeout, 0.1)));
  while (SteadyClock::now() < deadline) {
    spinOnce(0.01);
    if (!s.rgb || !s.depth) continue;
    if (stampSeconds(s.rgb->header.stamp) + 1e-3 < requested || stampSeconds(s.depth->header.stamp) + 1e-3 < requested) {
      continue;
    }
    frame.color = toBgr(*s.rgb);
    frame.depth = toDepthMeters(*s.depth, c.depth_scale, c.max_depth);
    if (frame.color.empty() || frame.depth.empty()) {
      G2_ERROR("未対応の画像エンコーディング: " << s.rgb->encoding << " / " << s.depth->encoding);
      return false;
    }
    frame.intrinsics = s.info ? fromCameraInfo(*s.info) : intrinsicsFromConfig(c);
    if (!s.info) G2_WARN(cameraName(camera) << ": camera_info が無いため設定ファイルの内部パラメータを使います");
    frame.stamp = stampSeconds(s.rgb->header.stamp);
    if (frame.depth.size() != frame.color.size()) {
      G2_ERROR(cameraName(camera) << ": RGB と深度の解像度が一致しません");
      return false;
    }
    return true;
  }
  G2_ERROR(cameraName(camera) << " カメラの画像を " << timeout << " 秒以内に受信できませんでした");
  return false;
}

bool IsaacSimRobot::sleepUntil(double t) {
  auto last_progress = SteadyClock::now();
  double last_sim = now();
  while (now() < t) {
    spinOnce(0.002);
    const double sim = now();
    if (sim > last_sim) {
      last_sim = sim;
      last_progress = SteadyClock::now();
    } else if (std::chrono::duration<double>(SteadyClock::now() - last_progress).count() > config_.sim.clock_timeout) {
      G2_ERROR("/clock が " << config_.sim.clock_timeout << " 秒間進みません (シミュレーションが停止している?)");
      return false;
    }
  }
  return true;
}

}  // namespace g2
