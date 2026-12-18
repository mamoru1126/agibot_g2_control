#include "g2/task/collision_checker.hpp"

#include <sstream>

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

std::optional<std::string> CollisionChecker::checkConfiguration(const Eigen::VectorXd& q_full,
                                                                const Vector7& q_arm) const {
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
  // A trajectory may start in (near) contact, e.g. from an initial pose just above the toaster:
  // samples are ignored until the first collision-free one, after which everything must be free.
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
