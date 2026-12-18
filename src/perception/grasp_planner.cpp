#include "g2/perception/grasp_planner.hpp"

#include "g2/core/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace g2 {

std::optional<double> graspTcpHeight(const TaskConfig& task, double bun_height) {
  const double h = std::max(task.grasp_height_ratio * bun_height, task.min_tcp_height);
  if (h > bun_height - task.tcp_top_margin) return std::nullopt;
  return h;
}

GraspPlanner::GraspPlanner(TaskConfig task, GripperConfig gripper, ToasterConfig toaster)
    : task_(std::move(task)), gripper_(std::move(gripper)), toaster_(std::move(toaster)), mapping_(gripper_) {}

double GraspPlanner::yawFor(const BunDetection& bun) const {
  const Eigen::Vector2d d = bun.center.head<2>() - task_.yaw_origin;
  const double yaw = std::atan2(d.y(), d.x());
  return std::clamp(yaw, -task_.approach_yaw_limit, task_.approach_yaw_limit);
}

std::optional<GraspPlan> GraspPlanner::planGrasp(const BunDetection& bun, std::string* error) const {
  return planGrasp(bun, yawFor(bun), error);
}

std::optional<GraspPlan> GraspPlanner::planGrasp(const BunDetection& bun, double yaw, std::string* error) const {
  const auto fail = [&](const std::string& why) -> std::optional<GraspPlan> {
    if (error) *error = why;
    return std::nullopt;
  };
  const double max_open = mapping_.maxOpening();
  if (bun.diameter + 0.006 > max_open) {
    std::ostringstream os;
    os << "bun diameter " << bun.diameter << " m does not fit in the gripper (max " << max_open << " m)";
    return fail(os.str());
  }
  const auto tcp_height = graspTcpHeight(task_, bun.height);
  if (!tcp_height) {
    std::ostringstream os;
    os << "bun height " << bun.height << " m is too low for a side grasp (min TCP height "
       << task_.min_tcp_height << " m)";
    return fail(os.str());
  }
  GraspPlan plan;
  plan.yaw = yaw;
  plan.open_width = std::min(bun.diameter + gripper_.opening_margin, max_open);
  plan.close_width = std::max(0.0, bun.diameter - gripper_.squeeze);
  plan.tcp_height = *tcp_height;

  const Eigen::Matrix3d rot = sideGraspRotation(yaw, task_.approach_pitch);
  const Eigen::Vector3d approach = rot.col(2);
  const Eigen::Vector3d grasp_p(bun.center.x(), bun.center.y(), bun.table_z + plan.tcp_height);

  plan.grasp = makePose(grasp_p, Eigen::Quaterniond(rot));
  plan.pregrasp = makePose(grasp_p - task_.pregrasp_distance * approach, Eigen::Quaterniond(rot));
  plan.via = makePose(plan.pregrasp.translation() + Eigen::Vector3d(0.0, 0.0, task_.via_height),
                      Eigen::Quaterniond(rot));
  plan.lift = makePose(grasp_p + Eigen::Vector3d(0.0, 0.0, task_.lift_height), Eigen::Quaterniond(rot));
  return plan;
}

Pose GraspPlanner::toasterFrame() const {
  Pose t = Pose::Identity();
  t.linear() = Eigen::AngleAxisd(toaster_.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation() = toaster_.base_center;
  return t;
}

Eigen::Vector3d GraspPlanner::openingCenter() const {
  const Eigen::Vector3d local(0.5 * toaster_.body_size.x(), toaster_.cavity_lateral_offset,
                              toaster_.cavity_floor_height + 0.5 * toaster_.cavity_size.z());
  return toasterFrame() * local;
}

double GraspPlanner::rackHeight() const {
  return toaster_.base_center.z() + toaster_.cavity_floor_height + toaster_.rack_height;
}

bool GraspPlanner::insideCavity(const Eigen::Vector3d& p, double margin) const {
  const Eigen::Vector3d local = toasterFrame().inverse() * p;
  const double front = 0.5 * toaster_.body_size.x();
  const double back = front - toaster_.cavity_size.x();
  const double half_w = 0.5 * toaster_.cavity_size.y();
  const double floor = toaster_.cavity_floor_height;
  return local.x() <= front - margin && local.x() >= back + margin &&
         std::abs(local.y() - toaster_.cavity_lateral_offset) <= half_w - margin &&
         local.z() >= floor + margin && local.z() <= floor + toaster_.cavity_size.z() - margin;
}

Pose GraspPlanner::flipped(const Pose& tcp) {
  Pose out = tcp;
  out.linear() = tcp.linear() * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return out;
}

std::optional<PlacePlan> GraspPlanner::planPlace(const BunDetection& bun, double yaw_offset, double lateral,
                                                 std::string* error) const {
  const auto fail = [&](const std::string& why) -> std::optional<PlacePlan> {
    if (error) *error = why;
    return std::nullopt;
  };
  if (std::abs(yaw_offset) > 1.0) return fail("insertion yaw offset is too large");
  PlacePlan plan;
  plan.rack_z = rackHeight();
  plan.yaw_offset = yaw_offset;
  plan.lateral = lateral;
  const auto tcp_height = graspTcpHeight(task_, bun.height);
  if (!tcp_height) return fail("bun is too low for a side grasp");
  // The hand pitch changes from approach_pitch to place_pitch while carrying, which tilts the bun
  // about the finger axis by the difference.
  const double tilt = std::abs(task_.approach_pitch - task_.place_pitch);
  const double radius = 0.5 * bun.diameter;
  const double below_tcp = *tcp_height * std::cos(tilt) + radius * std::sin(tilt);
  const double above_tcp = (bun.height - *tcp_height) * std::cos(tilt) + radius * std::sin(tilt);
  const double cavity_top = toaster_.base_center.z() + toaster_.cavity_floor_height + toaster_.cavity_size.z();
  const double tcp_z = plan.rack_z + task_.place_clearance + below_tcp;
  if (tcp_z + above_tcp + 0.005 > cavity_top) {
    std::ostringstream os;
    os << "bun (height " << bun.height << " m) is too tall for the toaster cavity";
    return fail(os.str());
  }
  if (bun.diameter + 0.02 > toaster_.cavity_size.y()) return fail("bun is too wide for the toaster cavity");

  const Pose toaster = toasterFrame();
  const Eigen::Vector3d axis = -(toaster.linear() * Eigen::Vector3d::UnitX());  // straight into the cavity
  const Eigen::Vector3d left(-axis.y(), axis.x(), 0.0);
  plan.insert_direction = Eigen::AngleAxisd(yaw_offset, Eigen::Vector3d::UnitZ()) * axis;
  const Eigen::Vector3d& in = plan.insert_direction;
  const double yaw = std::atan2(in.y(), in.x());
  const Eigen::Quaterniond rot(sideGraspRotation(yaw, task_.place_pitch));
  // Travel along `in` that takes the TCP place_depth beyond the opening plane.
  const double depth = task_.place_depth / std::max(0.5, std::cos(yaw_offset));

  Eigen::Vector3d place_p = openingCenter() + lateral * left.normalized() + depth * in;
  place_p.z() = tcp_z;
  plan.place = makePose(place_p, rot);
  plan.preplace = makePose(place_p - (depth + task_.preplace_clearance) * in, rot);
  plan.lowered = makePose(place_p - Eigen::Vector3d(0.0, 0.0, task_.place_clearance + 0.002), rot);
  plan.retreat = makePose(plan.lowered.translation() - (depth + task_.retreat_distance) * in, rot);
  plan.retreat_up = makePose(plan.retreat.translation() + Eigen::Vector3d(0.0, 0.0, task_.retreat_up), rot);

  // The whole bun must end up inside the cavity (behind the opening, clear of the side walls).
  const double mid_z = plan.rack_z + 0.5 * bun.height;
  for (int k = 0; k < 16; ++k) {
    const double a = 2.0 * M_PI * k / 16.0;
    const Eigen::Vector3d p(place_p.x() + radius * std::cos(a), place_p.y() + radius * std::sin(a), mid_z);
    if (!insideCavity(p, -0.002)) {
      const double toward_back = (p - place_p).dot(in);
      if (toward_back < -0.5 * radius) return fail("bun would stick out of the toaster (increase task.place_depth)");
      return fail("place pose is not inside the toaster cavity (check the toaster configuration)");
    }
  }
  return plan;
}

}  // namespace g2
