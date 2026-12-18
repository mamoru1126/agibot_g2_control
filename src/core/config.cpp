#include "g2/core/config.hpp"

#include "g2/core/geometry.hpp"

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <stdexcept>

namespace g2 {
namespace {

namespace fs = std::filesystem;

template <typename T>
T get(const YAML::Node& node, const char* key, const T& fallback) {
  if (!node || !node[key]) {
    return fallback;
  }
  return node[key].as<T>();
}

Eigen::Vector3d getVec3(const YAML::Node& node, const char* key, const Eigen::Vector3d& fallback) {
  if (!node || !node[key]) {
    return fallback;
  }
  const auto v = node[key].as<std::vector<double>>();
  if (v.size() != 3) {
    throw std::runtime_error(std::string("config: '") + key + "' must have 3 elements");
  }
  return Eigen::Vector3d(v[0], v[1], v[2]);
}

Eigen::Vector2d getVec2(const YAML::Node& node, const char* key, const Eigen::Vector2d& fallback) {
  if (!node || !node[key]) {
    return fallback;
  }
  const auto v = node[key].as<std::vector<double>>();
  if (v.size() != 2) {
    throw std::runtime_error(std::string("config: '") + key + "' must have 2 elements");
  }
  return Eigen::Vector2d(v[0], v[1]);
}

Vector7 getVec7(const YAML::Node& node, const char* key, const Vector7& fallback) {
  if (!node || !node[key]) {
    return fallback;
  }
  const auto v = node[key].as<std::vector<double>>();
  if (v.size() != static_cast<size_t>(kArmDof)) {
    throw std::runtime_error(std::string("config: '") + key + "' must have 7 elements");
  }
  Vector7 out;
  for (int i = 0; i < kArmDof; ++i) out[i] = v[static_cast<size_t>(i)];
  return out;
}

std::array<int, 3> getInt3(const YAML::Node& node, const char* key, const std::array<int, 3>& fallback) {
  if (!node || !node[key]) {
    return fallback;
  }
  const auto v = node[key].as<std::vector<int>>();
  if (v.size() != 3) {
    throw std::runtime_error(std::string("config: '") + key + "' must have 3 elements");
  }
  return {v[0], v[1], v[2]};
}

std::string resolvePath(const std::string& base_dir, const std::string& p) {
  if (p.empty()) return p;
  const fs::path path(p);
  if (path.is_absolute()) return path.lexically_normal().string();
  return (fs::path(base_dir) / path).lexically_normal().string();
}

CameraConfig parseCamera(const YAML::Node& node, const std::string& name) {
  CameraConfig c;
  c.name = name;
  if (!node) return c;
  c.parent_frame = get<std::string>(node, "parent_frame", "");
  c.translation = getVec3(node, "translation", Eigen::Vector3d::Zero());
  if (node["rotation_xyzw"]) {
    c.rotation = quaternionFromXyzw(node["rotation_xyzw"].as<std::vector<double>>());
  }
  c.width = get<int>(node, "width", 0);
  c.height = get<int>(node, "height", 0);
  c.fx = get<double>(node, "fx", 0.0);
  c.fy = get<double>(node, "fy", 0.0);
  c.cx = get<double>(node, "cx", 0.0);
  c.cy = get<double>(node, "cy", 0.0);
  c.distortion = get<std::vector<double>>(node, "distortion", {});
  c.depth_scale = get<double>(node, "depth_scale", 0.001);
  c.max_depth = get<double>(node, "max_depth", 3.0);
  return c;
}

}  // namespace

AppConfig loadConfig(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    throw std::runtime_error("failed to load config '" + path + "': " + e.what());
  }

  AppConfig cfg;
  cfg.config_path = fs::absolute(path).lexically_normal().string();
  cfg.base_dir = fs::path(cfg.config_path).parent_path().string();

  const YAML::Node r = root["robot"];
  RobotConfig& rc = cfg.robot;
  rc.urdf_path = resolvePath(cfg.base_dir, get<std::string>(r, "urdf", ""));
  rc.collision_model_path = resolvePath(cfg.base_dir, get<std::string>(r, "collision_model", ""));
  rc.self_collision_margin = get<double>(r, "self_collision_margin", rc.self_collision_margin);
  rc.tcp_frame = get<std::string>(r, "tcp_frame", rc.tcp_frame);
  rc.tcp_parent_frame = get<std::string>(r, "tcp_parent_frame", rc.tcp_parent_frame);
  if (r && (r["tcp_offset_xyz"] || r["tcp_offset_rpy"])) {
    const Eigen::Vector3d xyz = getVec3(r, "tcp_offset_xyz", rc.tcp_offset.translation());
    const Eigen::Vector3d rpy = getVec3(r, "tcp_offset_rpy", Eigen::Vector3d::Zero());
    rc.tcp_offset = Pose::Identity();
    rc.tcp_offset.linear() = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
    rc.tcp_offset.translation() = xyz;
  }
  rc.model_joints = get<std::vector<std::string>>(r, "model_joints", {});
  rc.joint_limit_margin = get<double>(r, "joint_limit_margin", rc.joint_limit_margin);
  rc.max_joint_velocity = get<double>(r, "max_joint_velocity", rc.max_joint_velocity);
  rc.max_joint_acceleration = get<double>(r, "max_joint_acceleration", rc.max_joint_acceleration);
  rc.max_cartesian_speed = get<double>(r, "max_cartesian_speed", rc.max_cartesian_speed);
  rc.max_tracking_error = get<double>(r, "max_tracking_error", rc.max_tracking_error);
  rc.impedance_kp = getVec7(r, "impedance_kp", rc.impedance_kp);
  rc.servo_rate_hz = get<double>(r, "servo_rate_hz", rc.servo_rate_hz);
  rc.servo_control_period = get<double>(r, "servo_control_period", rc.servo_control_period);
  rc.home_from_current = get<bool>(r, "home_from_current", rc.home_from_current);
  rc.home_joints = getVec7(r, "home_joints", rc.home_joints);
  rc.settle_tolerance = get<double>(r, "settle_tolerance", rc.settle_tolerance);
  rc.settle_timeout = get<double>(r, "settle_timeout", rc.settle_timeout);

  const YAML::Node g = root["gripper"];
  GripperConfig& gc = cfg.gripper;
  gc.group = get<std::string>(g, "group", gc.group);
  gc.open_position = get<double>(g, "open_position", gc.open_position);
  gc.closed_position = get<double>(g, "closed_position", gc.closed_position);
  if (g && g["opening_table"]) {
    gc.opening_table.clear();
    for (const auto& row : g["opening_table"]) {
      const auto v = row.as<std::vector<double>>();
      if (v.size() != 2) throw std::runtime_error("config: gripper.opening_table rows must be [position, opening]");
      gc.opening_table.emplace_back(v[0], v[1]);
    }
    if (gc.opening_table.size() < 2) throw std::runtime_error("config: gripper.opening_table needs at least 2 rows");
  }
  gc.opening_margin = get<double>(g, "opening_margin", gc.opening_margin);
  gc.squeeze = get<double>(g, "squeeze", gc.squeeze);
  gc.grasp_check_margin = get<double>(g, "grasp_check_margin", gc.grasp_check_margin);
  gc.move_time = get<double>(g, "move_time", gc.move_time);
  gc.velocity = get<double>(g, "velocity", gc.velocity);
  gc.sim_joint = get<std::string>(g, "sim_joint", gc.sim_joint);
  gc.sim_scale = get<double>(g, "sim_scale", gc.sim_scale);
  gc.sim_offset = get<double>(g, "sim_offset", gc.sim_offset);

  const YAML::Node cams = root["cameras"];
  cfg.head_camera = parseCamera(cams ? cams["head"] : YAML::Node(), "head");
  cfg.hand_camera = parseCamera(cams ? cams["hand_left"] : YAML::Node(), "hand_left");

  const YAML::Node b = root["perception"] ? root["perception"]["bun"] : YAML::Node();
  BunDetectionConfig& bc = cfg.bun;
  bc.hsv_low = getInt3(b, "hsv_low", bc.hsv_low);
  bc.hsv_high = getInt3(b, "hsv_high", bc.hsv_high);
  bc.min_area_px = get<int>(b, "min_area_px", bc.min_area_px);
  bc.morph_kernel = get<int>(b, "morph_kernel", bc.morph_kernel);
  bc.support_band_px = get<int>(b, "support_band_px", bc.support_band_px);
  bc.min_diameter = get<double>(b, "min_diameter", bc.min_diameter);
  bc.max_diameter = get<double>(b, "max_diameter", bc.max_diameter);
  bc.min_height = get<double>(b, "min_height", bc.min_height);
  bc.max_height = get<double>(b, "max_height", bc.max_height);
  bc.max_depth = get<double>(b, "max_depth", bc.max_depth);

  const YAML::Node t = root["toaster"];
  ToasterConfig& tc = cfg.toaster;
  tc.base_center = getVec3(t, "base_center", tc.base_center);
  tc.yaw = get<double>(t, "yaw", tc.yaw);
  tc.body_size = getVec3(t, "body_size", tc.body_size);
  tc.cavity_size = getVec3(t, "cavity_size", tc.cavity_size);
  tc.cavity_floor_height = get<double>(t, "cavity_floor_height", tc.cavity_floor_height);
  tc.cavity_lateral_offset = get<double>(t, "cavity_lateral_offset", tc.cavity_lateral_offset);
  tc.rack_height = get<double>(t, "rack_height", tc.rack_height);
  tc.door_length = get<double>(t, "door_length", tc.door_length);
  tc.door_thickness = get<double>(t, "door_thickness", tc.door_thickness);

  const YAML::Node k = root["task"];
  TaskConfig& kc = cfg.task;
  kc.approach_pitch = get<double>(k, "approach_pitch", kc.approach_pitch);
  kc.place_pitch = get<double>(k, "place_pitch", kc.place_pitch);
  kc.grasp_height_ratio = get<double>(k, "grasp_height_ratio", kc.grasp_height_ratio);
  kc.min_tcp_height = get<double>(k, "min_tcp_height", kc.min_tcp_height);
  kc.tcp_top_margin = get<double>(k, "tcp_top_margin", kc.tcp_top_margin);
  kc.pregrasp_distance = get<double>(k, "pregrasp_distance", kc.pregrasp_distance);
  kc.via_height = get<double>(k, "via_height", kc.via_height);
  kc.lift_height = get<double>(k, "lift_height", kc.lift_height);
  kc.approach_yaw_limit = get<double>(k, "approach_yaw_limit", kc.approach_yaw_limit);
  kc.yaw_origin = getVec2(k, "yaw_origin", kc.yaw_origin);
  kc.preplace_clearance = get<double>(k, "preplace_clearance", kc.preplace_clearance);
  if (k["place_yaw_offsets"]) kc.place_yaw_offsets = k["place_yaw_offsets"].as<std::vector<double>>();
  if (k["place_lateral_offsets"]) kc.place_lateral_offsets = k["place_lateral_offsets"].as<std::vector<double>>();
  if (kc.place_yaw_offsets.empty() || kc.place_lateral_offsets.empty()) {
    throw std::runtime_error("config: task.place_yaw_offsets / place_lateral_offsets must not be empty");
  }
  kc.place_clearance = get<double>(k, "place_clearance", kc.place_clearance);
  kc.place_depth = get<double>(k, "place_depth", kc.place_depth);
  kc.retreat_distance = get<double>(k, "retreat_distance", kc.retreat_distance);
  kc.retreat_up = get<double>(k, "retreat_up", kc.retreat_up);
  kc.bun_mass = get<double>(k, "bun_mass", kc.bun_mass);
  kc.set_payload = get<bool>(k, "set_payload", kc.set_payload);
  kc.max_detection_attempts = get<int>(k, "max_detection_attempts", kc.max_detection_attempts);
  kc.max_head_wrist_disagreement = get<double>(k, "max_head_wrist_disagreement", kc.max_head_wrist_disagreement);
  kc.contact_torque_threshold = get<double>(k, "contact_torque_threshold", kc.contact_torque_threshold);
  kc.linear_speed = get<double>(k, "linear_speed", kc.linear_speed);
  kc.angular_speed = get<double>(k, "angular_speed", kc.angular_speed);
  kc.return_home = get<bool>(k, "return_home", kc.return_home);

  const YAML::Node s = root["scene"];
  SceneConfig& sc = cfg.scene;
  sc.initial_joints = get<std::map<std::string, double>>(s, "initial_joints", {});
  sc.table_height = get<double>(s, "table_height", sc.table_height);
  sc.table_center = getVec2(s, "table_center", sc.table_center);
  sc.table_size = getVec2(s, "table_size", sc.table_size);
  sc.bun_xy = getVec2(s, "bun_xy", sc.bun_xy);
  sc.bun_diameter = get<double>(s, "bun_diameter", sc.bun_diameter);
  sc.bun_height = get<double>(s, "bun_height", sc.bun_height);
  sc.bun_mass = get<double>(s, "bun_mass", sc.bun_mass);

  const YAML::Node m = root["sim"];
  SimConfig& mc = cfg.sim;
  mc.joint_damping = getVec7(m, "joint_damping", mc.joint_damping);
  mc.position_mode_kp = getVec7(m, "position_mode_kp", mc.position_mode_kp);
  mc.physics_rate = get<double>(m, "physics_rate", mc.physics_rate);
  mc.depth_noise = get<double>(m, "depth_noise", mc.depth_noise);
  mc.seed = get<unsigned>(m, "seed", mc.seed);
  mc.topic_prefix = get<std::string>(m, "topic_prefix", mc.topic_prefix);
  mc.clock_timeout = get<double>(m, "clock_timeout", mc.clock_timeout);

  if (rc.collision_model_path.empty()) {
    throw std::runtime_error("config: robot.collision_model is required");
  }
  if (rc.self_collision_margin < 0.0) {
    throw std::runtime_error("config: robot.self_collision_margin must not be negative");
  }
  if (rc.urdf_path.empty()) {
    throw std::runtime_error("config: robot.urdf is required");
  }
  return cfg;
}

}  // namespace g2
