#include "g2/robot/mock_robot.hpp"

#include "g2/core/logging.hpp"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>

namespace g2 {
namespace {

constexpr double kPadHalfHeight = 0.013;   // finger pad half height (TCP y)
constexpr double kFingerThickness = 0.022;

RobotModelOptions modelOptions(const AppConfig& config, std::vector<std::string> keep) {
  RobotModelOptions o;
  o.urdf_path = config.robot.urdf_path;
  o.tcp_frame = config.robot.tcp_frame;
  o.tcp_parent_frame = config.robot.tcp_parent_frame;
  o.tcp_offset = config.robot.tcp_offset;
  o.keep_joints = std::move(keep);
  o.lock_values = config.scene.initial_joints;
  return o;
}

Pose mountPose(const CameraConfig& c) {
  Pose p = Pose::Identity();
  p.linear() = c.rotation.toRotationMatrix();
  p.translation() = c.translation;
  return p;
}

}  // namespace

MockRobot::MockRobot(const AppConfig& config, MockRobotOptions options)
    : config_(config), options_(options), mapping_(config.gripper), scene_(config), rng_(config.sim.seed) {
  std::vector<std::string> arm(leftArmJointNames().begin(), leftArmJointNames().end());
  plant_ = std::make_unique<RobotModel>(modelOptions(config, arm));
  std::vector<std::string> controller_joints =
      config.robot.model_joints.empty() ? RobotModel::defaultKeepJoints() : config.robot.model_joints;
  for (const auto& name : RobotModel::defaultKeepJoints()) {
    if (std::find(controller_joints.begin(), controller_joints.end(), name) == controller_joints.end()) {
      controller_joints.push_back(name);
    }
  }
  controller_ = std::make_unique<SimulatedG2Controller>(
      modelOptions(config, controller_joints), config.sim, config.robot.impedance_kp);

  for (const auto& n : RobotModel::defaultKeepJoints()) fixed_joints_[n] = 0.0;
  for (const auto& n : config.robot.model_joints) fixed_joints_.emplace(n, 0.0);
  for (const auto& n : rightArmJointNames()) fixed_joints_[n] = 0.0;
  for (const auto& [name, value] : config.scene.initial_joints) {
    if (fixed_joints_.count(name)) fixed_joints_[name] = value;
  }
  const auto& names = leftArmJointNames();
  for (int i = 0; i < kArmDof; ++i) {
    const auto it = config.scene.initial_joints.find(names[static_cast<size_t>(i)]);
    q_[i] = it != config.scene.initial_joints.end() ? it->second : 0.0;
    fixed_joints_.erase(names[static_cast<size_t>(i)]);
  }
  plant_q_ = plant_->neutralConfiguration();
  plant_->setArm(plant_q_, q_);
  ctrl_q_ = controller_->model().neutralConfiguration();
  controller_->model().setNamed(ctrl_q_, fixed_joints_);
  dt_ = 1.0 / std::max(100.0, config.sim.physics_rate);
  controller_->reset(q_, t_);
  effort_ = controller_->driveCommand(t_, controllerConfiguration()).effort_feedforward;  // at rest: gravity

  gripper_pos_ = config.gripper.open_position;
  gripper_cmd_ = gripper_pos_;

  bun_.diameter = config.scene.bun_diameter;
  bun_.height = config.scene.bun_height;
  const Eigen::Vector2d xy = config.scene.bun_xy + options.bun_offset;
  bun_.bottom = Eigen::Vector3d(xy.x(), xy.y(), scene_.supportHeight(xy, 0.5 * bun_.diameter));
}

MockRobot::~MockRobot() = default;

bool MockRobot::connect(std::string* /*error*/) {
  connected_ = true;
  return true;
}

Eigen::VectorXd MockRobot::controllerConfiguration() const {
  Eigen::VectorXd q = ctrl_q_;
  controller_->model().setArm(q, q_);
  return q;
}

Pose MockRobot::tcpPose() const {
  Eigen::VectorXd q = plant_q_;
  plant_->setArm(q, q_);
  return plant_->tcpPose(q);
}

bool MockRobot::readState(RobotState& state) {
  state.stamp = t_;
  state.joints.clear();
  for (const auto& [name, value] : fixed_joints_) state.joints[name] = JointReading{value, 0.0, 0.0};
  const auto& names = leftArmJointNames();
  std::normal_distribution<double> noise(0.0, options_.effort_noise);
  for (int i = 0; i < kArmDof; ++i) {
    const double e = effort_[i] + (options_.effort_noise > 0.0 ? noise(rng_) : 0.0);
    state.joints[names[static_cast<size_t>(i)]] = JointReading{q_[i], v_[i], e};
  }
  return connected_;
}

bool MockRobot::readGripper(GripperState& state) {
  state.position = gripper_pos_;
  state.velocity = gripper_vel_;
  state.effort = 0.0;
  state.valid = connected_;
  return connected_;
}

RobotHealth MockRobot::health() {
  RobotHealth h;
  if (options_.fault_time > 0.0 && t_ >= options_.fault_time) {
    h.ok = false;
    h.message = "injected fault (mock)";
  }
  return h;
}

bool MockRobot::setControlMode(ControlMode mode) {
  controller_->setControlMode(mode);
  return true;
}

bool MockRobot::setJointImpedance(const Vector7& kp) {
  controller_->setJointImpedance(kp);
  return true;
}

bool MockRobot::setPayload(double mass, const Eigen::Vector3d& com_in_flange) {
  controller_->setPayload(mass, com_in_flange);
  return true;
}

bool MockRobot::servoLeftArm(const Vector7& q, double control_period) {
  if (!connected_) return false;
  controller_->servo(q, control_period, t_);
  ++servo_count_;
  return true;
}

bool MockRobot::commandGripper(double position, double velocity) {
  gripper_cmd_ = std::clamp(position, std::min(config_.gripper.open_position, config_.gripper.closed_position),
                            std::max(config_.gripper.open_position, config_.gripper.closed_position));
  gripper_speed_ = std::max(0.05, std::abs(velocity));
  return connected_;
}

CameraMount MockRobot::cameraMount(CameraId camera) const {
  const CameraConfig& c = camera == CameraId::kHead ? config_.head_camera : config_.hand_camera;
  return CameraMount{c.parent_frame, mountPose(c)};
}

bool MockRobot::captureRgbd(CameraId camera, RgbdFrame& frame, double /*timeout*/) {
  const CameraConfig& c = camera == CameraId::kHead ? config_.head_camera : config_.hand_camera;
  frame.intrinsics = intrinsicsFromConfig(c);
  frame.intrinsics.distortion.clear();
  const Eigen::VectorXd q = controllerConfiguration();
  const Pose base_T_optical = controller_->model().framePose(q, c.parent_frame) * mountPose(c);
  scene_.render(frame.intrinsics, base_T_optical, &bun_, config_.sim.depth_noise, rng_, frame.color, frame.depth);
  frame.stamp = t_;
  return true;
}

bool MockRobot::bunOnRack(double tolerance) const {
  const Eigen::Vector3d center = bun_.bottom + Eigen::Vector3d(0.0, 0.0, 0.5 * bun_.height);
  return !attached_ && std::abs(bun_.bottom.z() - scene_.rackHeight()) < tolerance &&
         scene_.insideCavity(Eigen::Vector3d(center.x(), center.y(), scene_.rackHeight() + 0.01), 0.0);
}

bool MockRobot::sleepUntil(double t) {
  while (t_ + 1e-9 < t) step(std::min(dt_, t - t_));
  return true;
}

void MockRobot::step(double dt) {
  // ---- arm: implicit PD drive + gravity feed-forward (same scheme as a PhysX joint drive)
  const DriveCommand cmd = controller_->driveCommand(t_, controllerConfiguration());
  plant_->setArm(plant_q_, q_);
  Eigen::VectorXd v_full = Eigen::VectorXd::Zero(plant_->nv());
  plant_->setArmTangent(v_full, v_);
  const Matrix7 m7 = plant_->armMassMatrix(plant_q_);
  const Vector7 h7 = plant_->armTangent(plant_->inverseDynamics(plant_q_, v_full, Eigen::VectorXd::Zero(plant_->nv())));
  Matrix7 lhs = m7;
  lhs.diagonal() += dt * cmd.damping + dt * dt * cmd.stiffness;
  const Vector7 rhs = m7 * v_ + dt * (cmd.effort_feedforward + cmd.stiffness.cwiseProduct(cmd.position_target - q_) +
                                      cmd.damping.cwiseProduct(cmd.velocity_target) - h7);
  v_ = lhs.ldlt().solve(rhs);
  q_ += dt * v_;
  const Vector7 lo = plant_->armLowerLimits();
  const Vector7 hi = plant_->armUpperLimits();
  for (int i = 0; i < kArmDof; ++i) {
    if (q_[i] < lo[i] || q_[i] > hi[i]) {
      q_[i] = std::clamp(q_[i], lo[i], hi[i]);
      v_[i] = 0.0;
    }
  }
  effort_ = SimulatedG2Controller::emulatedEffort(cmd, q_, v_);

  // ---- gripper (rate-limited position) and bun contact
  const double before = gripper_pos_;
  const double max_step = gripper_speed_ * dt;
  gripper_pos_ += std::clamp(gripper_cmd_ - gripper_pos_, -max_step, max_step);
  const Pose tcp = tcpPose();
  if (!attached_) {
    const double tcp_h = tcp.translation().z() - bun_.bottom.z();
    const double lateral = (tcp.translation().head<2>() - bun_.bottom.head<2>()).norm();
    const double width = 2.0 * bun_.radiusAt(std::max(0.0, tcp_h - kPadHalfHeight));
    const double opening = mapping_.positionToOpening(gripper_pos_);
    if (lateral < 0.015 && tcp_h > 0.15 * bun_.height && tcp_h < 0.95 * bun_.height && opening <= width &&
        mapping_.positionToOpening(before) > width - 1e-4) {
      attached_ = true;
      attached_width_ = width;
      tcp_bun_bottom_ = tcp.inverse() * bun_.bottom;
      tcp_bun_points_.clear();
      for (const auto& p : bun_.surfacePoints()) tcp_bun_points_.push_back(tcp.inverse() * p);
      plant_->setPayload(config_.scene.bun_mass, tcp.inverse() * (bun_.bottom + Eigen::Vector3d(0, 0, 0.5 * bun_.height)));
      G2_DEBUG("mock: bun grasped (width " << width << " m)");
    }
  }
  if (attached_) {
    const double min_opening = attached_width_ - 0.002;  // slight squeeze
    if (mapping_.positionToOpening(gripper_pos_) < min_opening) gripper_pos_ = mapping_.openingToPosition(min_opening);
    if (mapping_.positionToOpening(gripper_pos_) > attached_width_ + 0.003) {
      attached_ = false;
      plant_->clearPayload();
      bun_.bottom.z() = scene_.supportHeight(bun_.bottom.head<2>(), 0.5 * bun_.diameter);
      G2_DEBUG("mock: bun released at " << bun_.bottom.transpose());
    } else {
      bun_.bottom = tcp * tcp_bun_bottom_;
    }
  }
  gripper_vel_ = (gripper_pos_ - before) / dt;

  t_ += dt;
  ++steps_;
  if (options_.check_collisions && steps_ % 10 == 0) checkCollisions();
}

void MockRobot::addCollision(const std::string& part, const std::string& obstacle, const Eigen::Vector3d& p) {
  for (auto it = collisions_.rbegin(); it != collisions_.rend(); ++it) {
    if (t_ - it->time > 0.5) break;
    if (it->part == part && it->obstacle == obstacle) return;
  }
  collisions_.push_back(CollisionEvent{t_, part, obstacle, p});
  G2_WARN("mock: collision " << part << " <-> " << obstacle << " at " << p.transpose() << " (t=" << t_ << ")");
}

void MockRobot::checkCollisions() {
  const Pose tcp = tcpPose();
  static const char* kParts[] = {"fingers", "gripper base", "wrist camera", "flange"};
  const auto boxes = omnipickerCollisionBoxes();
  std::string what;
  for (size_t b = 0; b < boxes.size(); ++b) {
    for (const auto& p_tcp : boxes[b].samplePoints(3)) {
      const Eigen::Vector3d p = tcp * p_tcp;
      if (scene_.insideObstacle(p, 0.0, &what)) addCollision(kParts[b], what, p);
    }
  }
  // Arm links (spheres around the joint origins).
  Eigen::VectorXd q = plant_q_;
  plant_->setArm(q, q_);
  for (const char* link : {"arm_l_link4", "arm_l_link5", "arm_l_link6", "arm_l_end_link"}) {
    const Eigen::Vector3d p = plant_->framePose(q, link).translation();
    if (scene_.insideObstacle(p, 0.045, &what)) addCollision(link, what, p);
  }
  // Conservative link-level self-collision check in the mock backend. Adjacent arm links and
  // the end-link/gripper joint are intentionally excluded; non-adjacent robot parts are checked.
  struct Sphere {
    std::string name;
    Eigen::Vector3d center;
    double radius;
  };
  std::vector<Sphere> spheres;
  const auto add = [&](const char* name, double radius) {
    if (plant_->hasFrame(name)) {
      spheres.push_back({name, plant_->framePose(q, name).translation(), radius});
    }
  };
  add("body_link5", 0.120);
  add("head_link3", 0.090);
  for (const char* name : {"arm_l_link2", "arm_l_link3", "arm_l_link4",
                           "arm_l_link5", "arm_l_link6", "arm_l_link7", "arm_l_end_link",
                           "gripper_l_base_link"}) {
    add(name, name == std::string("arm_l_link6") ? 0.05235
          : name == std::string("arm_l_link7") ? 0.04458
          : name == std::string("gripper_l_base_link") ? 0.055
          : 0.075);
  }
  for (const char* name : {"arm_r_link2", "arm_r_link3", "arm_r_link4",
                           "arm_r_link5", "arm_r_link6", "arm_r_link7", "arm_r_end_link",
                           "gripper_r_base_link"}) {
    add(name, name == std::string("gripper_r_base_link") ? 0.055 : 0.075);
  }
  for (size_t i = 0; i < spheres.size(); ++i) {
    for (size_t j = i + 1; j < spheres.size(); ++j) {
      const std::string& a = spheres[i].name;
      const std::string& b = spheres[j].name;
      const bool torsoForearm = (a == "body_link5" && b == "arm_l_link5") ||
                                (b == "body_link5" && a == "arm_l_link5");
      if (torsoForearm) continue;
      const bool bodyWrist =
          (a == "body_link5" &&
           (b == "arm_r_link6" || b == "arm_r_link7" ||
            b == "arm_r_end_link" || b.find("gripper_r") == 0)) ||
          (b == "body_link5" &&
           (a == "arm_r_link6" || a == "arm_r_link7" ||
            a == "arm_r_end_link" || a.find("gripper_r") == 0));
      if (bodyWrist) continue;
      const bool adjacent =
          (a == "arm_l_link2" && b == "arm_l_link3") || (b == "arm_l_link2" && a == "arm_l_link3") ||
          (a == "arm_l_link3" && b == "arm_l_link4") || (b == "arm_l_link3" && a == "arm_l_link4") ||
          (a == "arm_l_link4" && b == "arm_l_link5") || (b == "arm_l_link4" && a == "arm_l_link5") ||
          (a == "arm_l_link5" && b == "arm_l_link6") || (b == "arm_l_link5" && a == "arm_l_link6") ||
          (a == "arm_l_link6" && b == "arm_l_link7") || (b == "arm_l_link6" && a == "arm_l_link7") ||
          (a == "arm_l_link7" && b == "arm_l_end_link") ||
          (b == "arm_l_link7" && a == "arm_l_end_link") ||
          (a == "arm_l_link6" && b == "arm_l_end_link") ||
          (b == "arm_l_link6" && a == "arm_l_end_link") ||
          (a == "arm_l_end_link" && b == "gripper_l_base_link") ||
          (b == "arm_l_end_link" && a == "gripper_l_base_link") ||
          (a == "arm_r_link2" && b == "arm_r_link3") || (b == "arm_r_link2" && a == "arm_r_link3") ||
          (a == "arm_r_link3" && b == "arm_r_link4") || (b == "arm_r_link3" && a == "arm_r_link4") ||
          (a == "arm_r_link4" && b == "arm_r_link5") || (b == "arm_r_link4" && a == "arm_r_link5") ||
          (a == "arm_r_link5" && b == "arm_r_link6") || (b == "arm_r_link5" && a == "arm_r_link6") ||
          (a == "arm_r_link6" && b == "arm_r_link7") || (b == "arm_r_link6" && a == "arm_r_link7") ||
          (a == "arm_r_link7" && b == "arm_r_end_link") ||
          (b == "arm_r_link7" && a == "arm_r_end_link") ||
          (a == "arm_r_link6" && b == "arm_r_end_link") ||
          (b == "arm_r_link6" && a == "arm_r_end_link") ||
          (a == "arm_r_end_link" && b == "gripper_r_base_link") ||
          (b == "arm_r_end_link" && a == "gripper_r_base_link") ||
          (a.find("arm_l_link") == 0 && b.find("gripper_l") == 0) ||
          (b.find("arm_l_link") == 0 && a.find("gripper_l") == 0) ||
          (a.find("arm_r_link") == 0 && b.find("gripper_r") == 0) ||
          (b.find("arm_r_link") == 0 && a.find("gripper_r") == 0);
      if (adjacent) continue;
      const double distance = (spheres[i].center - spheres[j].center).norm();
      if (distance < spheres[i].radius + spheres[j].radius + 0.002) {
        addCollision(a, b + " (self)", 0.5 * (spheres[i].center + spheres[j].center));
      }
    }
  }
  if (torsoLeftForearmSeparation(*plant_, q) < 0.002) {
    const Eigen::Vector3d torso = plant_->framePose(q, "body_link5").translation();
    const Eigen::Vector3d forearm = plant_->framePose(q, "arm_l_link5").translation();
    addCollision("body_link5", "arm_l_link5 (self)", 0.5 * (torso + forearm));
  }
  // Fingers must pass around the bun (otherwise they would push it away). Skipped while the gripper
  // is closing (contact is expected then).
  if (!attached_ && std::abs(gripper_vel_) < 1e-6) {
    const double half = 0.5 * mapping_.positionToOpening(gripper_pos_);
    for (const double side : {1.0, -1.0}) {
      OrientedBox finger;
      finger.half = Eigen::Vector3d(0.5 * kFingerThickness, 0.031, 0.03);
      finger.pose = tcp * Pose(Eigen::Translation3d(side * (half + 0.5 * kFingerThickness), 0.0, -0.018));
      for (const auto& p : finger.samplePoints(3)) {
        const Eigen::Vector3d rel = p - bun_.bottom;
        const double r = bun_.radiusAt(rel.z());
        if (r > 0.0 && rel.head<2>().norm() < r) {
          addCollision("finger", "bun", p);
          break;
        }
      }
    }
  } else {
    for (const auto& p_tcp : tcp_bun_points_) {
      const Eigen::Vector3d p = tcp * p_tcp;
      if (scene_.insideObstacle(p, 0.0, &what)) addCollision("bun", what, p);
    }
  }
}

}  // namespace g2
