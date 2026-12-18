// Application configuration (loaded from config/g2_bread_to_toaster.yaml).
#pragma once

#include "g2/core/types.hpp"

#include <array>
#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace g2 {

struct CameraConfig {
  std::string name;
  std::string parent_frame;
  // Optical frame (OpenCV convention: x right, y down, z forward) in the parent frame.
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  std::vector<double> distortion;  // OpenCV order: k1, k2, p1, p2, k3, k4, k5, k6
  double depth_scale = 0.001;      // metres per unit for 16-bit depth images
  double max_depth = 3.0;
};

struct RobotConfig {
  std::string urdf_path;
  // Self-collision geometry (third_party/g2_description/collision/g2_self_collision.yaml).
  std::string collision_model_path;
  // Required clearance between the (padded) collision shapes of the robot when planning [m].
  double self_collision_margin = 0.01;
  std::string tcp_frame = "gripper_l_center_link";
  // Added to the URDF when it has no `tcp_frame` link (genie_sim_robot_model removed it).
  std::string tcp_parent_frame = "gripper_l_base_link";
  Pose tcp_offset = Pose(Eigen::Translation3d(0.0, 0.0, 0.13008) *
                         Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  std::vector<std::string> model_joints;  // joints kept movable in the Pinocchio model
  double joint_limit_margin = 0.05;
  double max_joint_velocity = 0.6;
  double max_joint_acceleration = 1.5;
  double max_cartesian_speed = 0.06;
  double max_tracking_error = 0.25;
  Vector7 impedance_kp = (Vector7() << 300, 300, 300, 360, 150, 150, 150).finished();
  double servo_rate_hz = 100.0;
  double servo_control_period = 0.012;
  bool home_from_current = true;
  Vector7 home_joints = Vector7::Zero();
  double settle_tolerance = 0.02;
  double settle_timeout = 2.0;
};

struct GripperConfig {
  std::string group = "left_tool";
  double open_position = -0.785;   // GDK left_tool position (fully open)
  double closed_position = 0.0;    // GDK left_tool position (fully closed)
  // Finger opening [m] as a function of the GDK position, from the OmniPicker URDF kinematics.
  // Pairs of (position, opening); interpolated linearly.
  std::vector<std::pair<double, double>> opening_table = {
      {-0.785, 0.0844}, {-0.714, 0.0790}, {-0.642, 0.0733}, {-0.571, 0.0673}, {-0.500, 0.0610},
      {-0.428, 0.0546}, {-0.357, 0.0480}, {-0.285, 0.0404}, {-0.214, 0.0309}, {-0.143, 0.0206},
      {-0.071, 0.0104}, {0.0, 0.0}};
  double opening_margin = 0.012;   // [m] open this much wider than the bun before approaching
  double squeeze = 0.02;           // [m] command this much narrower than the bun width
  double grasp_check_margin = 0.006;  // [m] measured opening must exceed the command by this much
  double move_time = 1.2;          // [s] time given to the gripper to move
  double velocity = 1.0;           // [rad/s] gripper joint speed passed to GDK
  std::string sim_joint = "idx31_gripper_l_inner_joint1";
  double sim_scale = 1.0;   // sim joint angle = sim_scale * gdk position + sim_offset
  double sim_offset = 0.0;
};

struct BunDetectionConfig {
  std::array<int, 3> hsv_low{5, 60, 70};     // OpenCV HSV (H: 0-180)
  std::array<int, 3> hsv_high{30, 255, 255};
  int min_area_px = 300;
  int morph_kernel = 5;
  int support_band_px = 12;
  double min_diameter = 0.05;
  double max_diameter = 0.13;
  double min_height = 0.025;
  double max_height = 0.09;
  double max_depth = 2.5;
};

struct ToasterConfig {
  Eigen::Vector3d base_center{0.784, 0.0, 0.80};  // centre of the footprint, on the table
  double yaw = M_PI;                               // direction the door side faces
  Eigen::Vector3d body_size{0.328, 0.341, 0.269};  // depth, width, height
  Eigen::Vector3d cavity_size{0.25, 0.26, 0.095};  // depth, width, height
  double cavity_floor_height = 0.06;               // cavity floor above the toaster base
  double cavity_lateral_offset = -0.04;            // along the toaster y axis
  double rack_height = 0.015;                      // rack above the cavity floor
  double door_length = 0.12;                       // open (drop-down) door, sim only
  double door_thickness = 0.02;
};

struct TaskConfig {
  double approach_pitch = 0.1745;    // [rad] approach tilted down (keeps the wrist clear of the table)
  double place_pitch = 0.0;          // [rad] hand pitch while inserting (wrist camera must clear the door frame)
  double grasp_height_ratio = 0.45;  // preferred TCP height / bun height
  double min_tcp_height = 0.036;     // [m] TCP above the support (finger half-thickness + clearance)
  double tcp_top_margin = 0.012;     // [m] TCP at least this far below the top of the bun
  double pregrasp_distance = 0.15;
  double via_height = 0.12;
  double lift_height = 0.06;
  double approach_yaw_limit = 0.6;
  Eigen::Vector2d yaw_origin{0.25, 0.20};
  double preplace_clearance = 0.12;
  // Placement candidates, tried in order (yaw offset of the insertion [rad], negative = from the
  // left arm's side; lateral shift of the bun in the opening towards the left [m]).
  std::vector<double> place_yaw_offsets = {0.0};
  std::vector<double> place_lateral_offsets = {0.0};
  double place_clearance = 0.005;
  double place_depth = 0.04;         // [m] TCP beyond the toaster opening when placing
  double retreat_distance = 0.15;
  double retreat_up = 0.10;
  double bun_mass = 0.04;
  bool set_payload = true;
  int max_detection_attempts = 3;
  double max_head_wrist_disagreement = 0.05;  // [m]
  double contact_torque_threshold = 6.0;      // [N m] unexpected-contact limit
  double linear_speed = 0.05;
  double angular_speed = 0.5;
  bool return_home = true;
};

// Scene used by the mock backend; the Isaac Sim launcher reads the same section.
struct SceneConfig {
  std::map<std::string, double> initial_joints;
  double table_height = 0.80;
  Eigen::Vector2d table_center{0.75, 0.10};
  Eigen::Vector2d table_size{0.70, 1.00};
  Eigen::Vector2d bun_xy{0.55, 0.30};
  double bun_diameter = 0.068;
  double bun_height = 0.052;
  double bun_mass = 0.04;
};

// Simulated G2 controller (mock and Isaac Sim backends).
struct SimConfig {
  // PhysX drive damping [N m s/rad] of the left arm (also used by the mock and the effort emulation).
  Vector7 joint_damping = (Vector7() << 23.0, 25.0, 14.0, 15.0, 2.1, 2.4, 2.4).finished();
  Vector7 position_mode_kp = Vector7::Constant(1500.0);  // stiffness emulating ControlMode::kJointPosition
  double physics_rate = 1000.0;   // [Hz] mock integration rate
  double depth_noise = 0.001;     // [m] mock depth noise (1 sigma)
  unsigned seed = 1;
  std::string topic_prefix = "/g2_sim";  // Isaac Sim ROS 2 topics
  double clock_timeout = 10.0;    // [s] wall time without /clock progress before giving up
};

struct AppConfig {
  std::string config_path;
  std::string base_dir;
  RobotConfig robot;
  GripperConfig gripper;
  CameraConfig head_camera;
  CameraConfig hand_camera;
  BunDetectionConfig bun;
  ToasterConfig toaster;
  TaskConfig task;
  SceneConfig scene;
  SimConfig sim;
};

// Loads the YAML configuration. Relative paths are resolved against the file's directory.
AppConfig loadConfig(const std::string& path);

}  // namespace g2
