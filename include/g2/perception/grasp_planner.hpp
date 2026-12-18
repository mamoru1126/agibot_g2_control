// Grasp and place poses for the bun-to-toaster task.
//
// The NT-D700 cavity is only ~9.5 cm high, so the bun is grasped from the side (fingers closing
// horizontally, approach tilted down by `approach_pitch` so that the wrist clears the table) and
// pushed horizontally into the toaster with the same hand orientation (the bun stays level).
// TCP convention (gripper_l_center_link): z = approach, x = finger closing direction,
// y = mostly down (wrist camera above the gripper). See sideGraspRotation().
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/gripper_mapping.hpp"
#include "g2/core/types.hpp"
#include "g2/perception/bun_detector.hpp"

#include <optional>
#include <string>

namespace g2 {

struct GraspPlan {
  double yaw = 0.0;      // approach direction in the base frame
  Pose via;              // above the pre-grasp pose (reached with a joint move)
  Pose pregrasp;         // wrist camera looks at the bun from here
  Pose grasp;
  Pose lift;
  double open_width = 0.0;   // [m] finger opening during the approach
  double close_width = 0.0;  // [m] commanded finger opening when grasping
  double tcp_height = 0.0;   // [m] TCP height above the bottom of the bun
};

// TCP height above the bottom of the bun used for grasping and placing (nullopt if the bun is too flat).
std::optional<double> graspTcpHeight(const TaskConfig& task, double bun_height);

struct PlacePlan {
  Pose preplace;     // in front of the toaster opening
  Pose place;        // bun inside the cavity, slightly above the rack
  Pose lowered;      // bun resting on the rack
  Pose retreat;      // gripper out of the toaster
  Pose retreat_up;   // clear of the toaster
  Eigen::Vector3d insert_direction = Eigen::Vector3d::UnitX();
  double rack_z = 0.0;
  double yaw_offset = 0.0;  // insertion direction relative to the toaster axis [rad]
  double lateral = 0.0;     // TCP shift at the opening, to the left of the toaster axis [m]
};

class GraspPlanner {
 public:
  GraspPlanner(TaskConfig task, GripperConfig gripper, ToasterConfig toaster);

  std::optional<GraspPlan> planGrasp(const BunDetection& bun, std::string* error = nullptr) const;
  // Same as planGrasp but keeps a given approach yaw (used after the wrist-camera refinement).
  std::optional<GraspPlan> planGrasp(const BunDetection& bun, double yaw, std::string* error = nullptr) const;
  std::optional<PlacePlan> planPlace(const BunDetection& bun, std::string* error = nullptr) const {
    return planPlace(bun, 0.0, 0.0, error);
  }
  // yaw_offset: insertion direction rotated about z from the toaster axis (negative = coming from
  // the left of the toaster as seen from the robot, i.e. from the left arm's side).
  // lateral: TCP shift in the opening plane, to the left of the toaster axis [m].
  std::optional<PlacePlan> planPlace(const BunDetection& bun, double yaw_offset, double lateral,
                                     std::string* error = nullptr) const;

  // Toaster frame: origin at the centre of its footprint, x pointing out of the door.
  Pose toasterFrame() const;
  Eigen::Vector3d openingCenter() const;  // centre of the cavity opening (base frame)
  double rackHeight() const;              // rack surface z (base frame)
  // Is `p` (base frame) inside the cavity volume?
  bool insideCavity(const Eigen::Vector3d& p, double margin = 0.0) const;

  // Rotates a TCP pose by pi about its approach axis (the gripper is symmetric).
  static Pose flipped(const Pose& tcp);

  double yawFor(const BunDetection& bun) const;

  const TaskConfig& task() const { return task_; }
  const GripperConfig& gripper() const { return gripper_; }
  const ToasterConfig& toaster() const { return toaster_; }

 private:
  TaskConfig task_;
  GripperConfig gripper_;
  ToasterConfig toaster_;
  GripperMapping mapping_;
};

}  // namespace g2
