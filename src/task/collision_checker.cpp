#include "g2/task/collision_checker.hpp"

#include <algorithm>
#include <functional>
#include <sstream>
#include <utility>

namespace g2 {

CollisionChecker::CollisionChecker(const RobotModel& model, const AppConfig& config) : model_(model), config_(config) {
  setTableHeight(config.scene.table_height);
}

void CollisionChecker::setTableHeight(double z) {
  // A large slab in front of the robot (x > 0.3 m) stands in for the table plane.
  config_.scene.table_height = z;
  config_.scene.table_center = Eigen::Vector2d(2.8, 0.0);
  config_.scene.table_size = Eigen::Vector2d(5.0, 10.0);
  scene_ = std::make_unique<Scene>(config_);
}

void CollisionChecker::setCarriedBun(const BunGeometry& bun, const Pose& tcp_at_grasp) {
  bun_points_tcp_.clear();
  for (const auto& p : bun.surfacePoints()) bun_points_tcp_.push_back(tcp_at_grasp.inverse() * p);
}

std::optional<std::string> CollisionChecker::checkSelfCollision(const Eigen::VectorXd& q_full,
                                                                const Vector7& q_arm) const {
  Eigen::VectorXd q = q_full;
  model_.setArm(q, q_arm);

  struct Sphere {
    std::string name;
    Eigen::Vector3d center;
    double radius;
  };
  std::vector<Sphere> spheres;
  const auto add = [&](const char* name, double radius) {
    if (model_.hasFrame(name)) {
      spheres.push_back({name, model_.framePose(q, name).translation(), radius});
    }
  };

  add("body_link5", 0.120);
  add("head_link3", 0.090);
  for (const char* name : {"arm_l_link2", "arm_l_link3", "arm_l_link4",
                           "arm_l_link5", "arm_l_link6", "arm_l_link7", "arm_l_end_link",
                           "gripper_l_base_link", "gripper_l_camera_link"}) {
    add(name, name == std::string("arm_l_link2") ? 0.085
          : name == std::string("arm_l_link3") ? 0.075
          : name == std::string("arm_l_link4") ? 0.070
          : name == std::string("arm_l_link5") ? 0.070
          : name == std::string("arm_l_link6") ? 0.05235
          : name == std::string("arm_l_link7") ? 0.04458
          : name == std::string("arm_l_end_link") ? 0.050
          : name == std::string("gripper_l_base_link") ? 0.055
          : 0.050);
  }
  for (const char* name : {"arm_r_link2", "arm_r_link3", "arm_r_link4",
                           "arm_r_link5", "arm_r_link6", "arm_r_link7", "arm_r_end_link",
                           "gripper_r_base_link"}) {
    add(name, name == std::string("gripper_r_base_link") ? 0.055 : 0.075);
  }

  const auto adjacent = [](const std::string& a, const std::string& b) {
    if (a.find("arm_l_link") == 0 && b.find("arm_l_link") == 0) {
      const std::vector<std::string> chain = {"arm_l_link1", "arm_l_link2", "arm_l_link3",
                                               "arm_l_link4", "arm_l_link5", "arm_l_link6",
                                               "arm_l_link7", "arm_l_end_link"};
      for (size_t i = 0; i + 1 < chain.size(); ++i) {
        if ((a == chain[i] && b == chain[i + 1]) || (b == chain[i] && a == chain[i + 1])) return true;
      }
    }
    if (a.find("arm_r_link") == 0 && b.find("arm_r_link") == 0) {
      const std::vector<std::string> chain = {"arm_r_link1", "arm_r_link2", "arm_r_link3",
                                               "arm_r_link4", "arm_r_link5", "arm_r_link6",
                                               "arm_r_link7", "arm_r_end_link"};
      for (size_t i = 0; i + 1 < chain.size(); ++i) {
        if ((a == chain[i] && b == chain[i + 1]) || (b == chain[i] && a == chain[i + 1])) return true;
      }
    }
    if ((a == "arm_l_end_link" && b == "gripper_l_base_link") ||
        (b == "arm_l_end_link" && a == "gripper_l_base_link") ||
        (a == "arm_r_end_link" && b == "gripper_r_base_link") ||
        (b == "arm_r_end_link" && a == "gripper_r_base_link")) {
      return true;
    }
    if ((a == "arm_l_end_link" || a.find("arm_l_link") == 0) && b.find("gripper_l") == 0) {
      if (a == "arm_l_link5" || a == "arm_l_link6" || a == "arm_l_link7" || a == "arm_l_end_link") return true;
    }
    if ((b == "arm_l_end_link" || b.find("arm_l_link") == 0) && a.find("gripper_l") == 0) {
      if (b == "arm_l_link5" || b == "arm_l_link6" || b == "arm_l_link7" || b == "arm_l_end_link") return true;
    }
    if ((a == "arm_r_end_link" || a.find("arm_r_link") == 0) && b.find("gripper_r") == 0) {
      if (a == "arm_r_link5" || a == "arm_r_link6" || a == "arm_r_link7" || a == "arm_r_end_link") return true;
    }
    if ((b == "arm_r_end_link" || b.find("arm_r_link") == 0) && a.find("gripper_r") == 0) {
      if (b == "arm_r_link5" || b == "arm_r_link6" || b == "arm_r_link7" || b == "arm_r_end_link") return true;
    }
    if ((a == "arm_l_link6" && b == "arm_l_end_link") ||
        (b == "arm_l_link6" && a == "arm_l_end_link") ||
        (a == "arm_l_link7" && b == "arm_l_end_link") ||
        (b == "arm_l_link7" && a == "arm_l_end_link") ||
        (a == "arm_r_link6" && b == "arm_r_end_link") ||
        (b == "arm_r_link6" && a == "arm_r_end_link") ||
        (a == "arm_r_link7" && b == "arm_r_end_link") ||
        (b == "arm_r_link7" && a == "arm_r_end_link")) {
      return true;
    }
    if (a.find("gripper_l") == 0 && b.find("gripper_l") == 0) return true;
    if (a.find("gripper_r") == 0 && b.find("gripper_r") == 0) return true;
    if (a == "body_link5" &&
        (b == "arm_r_link6" || b == "arm_r_link7" ||
         b == "arm_r_end_link" || b.find("gripper_r") == 0)) return true;
    if (b == "body_link5" &&
        (a == "arm_r_link6" || a == "arm_r_link7" ||
         a == "arm_r_end_link" || a.find("gripper_r") == 0)) return true;
    return false;
  };

  for (size_t i = 0; i < spheres.size(); ++i) {
    for (size_t j = i + 1; j < spheres.size(); ++j) {
      const bool torso_forearm = (spheres[i].name == "body_link5" && spheres[j].name == "arm_l_link5") ||
                                 (spheres[j].name == "body_link5" && spheres[i].name == "arm_l_link5");
      if (torso_forearm) continue;
      if (adjacent(spheres[i].name, spheres[j].name)) continue;
      const double clearance = 0.002 + margin_;
      const double distance = (spheres[i].center - spheres[j].center).norm();
      if (distance < spheres[i].radius + spheres[j].radius + clearance) {
        std::ostringstream os;
        os << spheres[i].name << " が " << spheres[j].name << " に自己干渉 ("
           << 0.5 * (spheres[i].center + spheres[j].center).transpose()
           << ", 球表面間距離 " << distance - spheres[i].radius - spheres[j].radius
           << " m, 左腕関節 " << q_arm.transpose() << ")";
        return os.str();
      }
    }
  }
  const double forearm_clearance = torsoLeftForearmSeparation(model_, q);
  if (forearm_clearance < 0.002 + margin_) {
    std::ostringstream os;
    os << "body_link5 が arm_l_link5 に自己干渉の可能性 (包含箱の分離下限 "
       << forearm_clearance << " m, 左腕関節 " << q_arm.transpose() << ")";
    return os.str();
  }
  return std::nullopt;
}

std::optional<std::string> CollisionChecker::checkConfiguration(const Eigen::VectorXd& q_full,
                                                                const Vector7& q_arm) const {
  if (const auto self = checkSelfCollision(q_full, q_arm)) return "自己干渉: " + *self;

  static const char* kParts[] = {"指", "グリッパー本体", "手先カメラ", "フランジ"};
  Eigen::VectorXd q = q_full;
  model_.setArm(q, q_arm);
  const Pose tcp = model_.tcpPose(q);
  std::string what;
  const auto boxes = omnipickerCollisionBoxes();
  for (size_t b = 0; b < boxes.size(); ++b) {
    for (const auto& p_tcp : boxes[b].samplePoints(3)) {
      const Eigen::Vector3d p = tcp * p_tcp;
      if (scene_->insideObstacle(p, margin_, &what)) {
        std::ostringstream os;
        os << kParts[b] << "が" << what << "に干渉 (" << p.transpose() << ")";
        return os.str();
      }
    }
  }
  for (const char* link : {"arm_l_link4", "arm_l_link5", "arm_l_link6", "arm_l_end_link"}) {
    const Eigen::Vector3d p = model_.framePose(q, link).translation();
    if (scene_->insideObstacle(p, 0.045 + margin_, &what)) {
      std::ostringstream os;
      os << link << " が" << what << "に干渉 (" << p.transpose() << ")";
      return os.str();
    }
  }
  for (const auto& p_tcp : bun_points_tcp_) {
    const Eigen::Vector3d p = tcp * p_tcp;
    {
      if (scene_->insideObstacle(p, 0.0, &what)) {
        std::ostringstream os;
        os << "パンが" << what << "に干渉 (" << p.transpose() << ")";
        return os.str();
      }
    }
  }
  return std::nullopt;
}

std::optional<std::string> CollisionChecker::checkTrajectory(const SampledTrajectory& traj,
                                                             const Eigen::VectorXd& q_full, int stride) const {
  const size_t n = traj.points.size();
  if (n == 0) return std::nullopt;
  for (size_t i = 0; i < n; ++i) {
    if (auto self = checkSelfCollision(q_full, traj.points[i])) {
      return "自己干渉: " + *self + " (sample " + std::to_string(i) + ")";
    }
  }
  const double clearance = 0.002 + margin_;
  std::function<bool(const Vector7&, const Vector7&, int)> forearm_segment_free;
  forearm_segment_free = [&](const Vector7& a, const Vector7& b, int depth) {
    const Vector7 midpoint = 0.5 * (a + b);
    Eigen::VectorXd q = q_full;
    model_.setArm(q, midpoint);
    const double separation = torsoLeftForearmSeparation(model_, q);
    // The pinned G2 collision geometry is within 1 m of each of the first five arm joint axes.
    // The torso is stationary with respect to the seven commanded arm joints.
    const double sweep_bound = (b - a).head<5>().cwiseAbs().sum();
    if (separation >= clearance + sweep_bound) return true;
    if (separation < clearance || depth >= 16) return false;
    return forearm_segment_free(a, midpoint, depth + 1) &&
           forearm_segment_free(midpoint, b, depth + 1);
  };
  for (size_t i = 1; i < n; ++i) {
    if (!forearm_segment_free(traj.points[i - 1], traj.points[i], 0)) {
      return "胴体と左前腕の区間無干渉を確認できません (samples " + std::to_string(i - 1) +
             "-" + std::to_string(i) + ")";
    }
  }
  // Environment contact at the start may be intentional, e.g. just above the toaster. Self
  // collision has already been checked at every sample, including the start.
  bool free_seen = !checkConfiguration(q_full, traj.points.front()).has_value();
  const size_t step = static_cast<size_t>(std::max(1, stride));
  for (size_t i = 0; i < n; i += step) {
    const size_t idx = std::min(i, n - 1);
    auto err = checkConfiguration(q_full, traj.points[idx]);
    if (!err) {
      free_seen = true;
    } else if (free_seen) {
      return err;
    }
  }
  auto last = checkConfiguration(q_full, traj.points.back());
  if (last) return last;
  return std::nullopt;
}

}  // namespace g2
