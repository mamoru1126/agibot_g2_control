#include "g2/task/collision_checker.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <sstream>
#include <utility>

namespace g2 {

namespace {

// Clearances above this are not refined (only small clearances matter for the checks).
constexpr double kClearanceCap = 0.3;
constexpr double kBunPointRadius = 0.005;

}  // namespace

std::string describeSelfCollision(const SelfCollisionResult& r) {
  std::ostringstream os;
  os << r.body_a << " と " << r.body_b << std::fixed << std::setprecision(1);
  if (r.contact_pair) {
    os << " の衝突形状 (パディングなし) のすき間 " << r.shape_clearance * 1000.0 << " mm (必要 "
       << r.required_clearance * 1000.0 << " mm)";
  } else {
    os << " のすき間 " << r.clearance * 1000.0 << " mm";
  }
  os << " (" << std::setprecision(3) << r.point.transpose() << ")";
  return os.str();
}

CollisionChecker::CollisionChecker(const RobotModel& model, const AppConfig& config)
    : model_(model), config_(config), self_margin_(config.robot.self_collision_margin) {
  self_ = std::make_unique<SelfCollisionModel>(config.robot.collision_model_path, model);
  self_->setPlanningMargin(self_margin_);
  self_->attach("gripper", model.tcpFrame(), omnipickerCollisionSpheres(), 0.0);
  setTableHeight(config.scene.table_height);
}

CollisionChecker::~CollisionChecker() = default;

void CollisionChecker::setTableHeight(double z) {
  // A large slab in front of the robot (x > 0.3 m) stands in for the table plane.
  config_.scene.table_height = z;
  config_.scene.table_center = Eigen::Vector2d(2.8, 0.0);
  config_.scene.table_size = Eigen::Vector2d(5.0, 10.0);
  scene_ = std::make_unique<Scene>(config_);
}

void CollisionChecker::setCarriedBun(const BunGeometry& bun, const Pose& tcp_at_grasp) {
  bun_points_tcp_.clear();
  std::vector<CollisionSphere> spheres;
  for (const auto& p : bun.surfacePoints()) {
    bun_points_tcp_.push_back(tcp_at_grasp.inverse() * p);
    spheres.push_back({bun_points_tcp_.back(), kBunPointRadius});
  }
  self_->attach("bun", model_.tcpFrame(), std::move(spheres), 0.0, {"gripper"});
}

void CollisionChecker::clearCarriedBun() {
  bun_points_tcp_.clear();
  self_->detach("bun");
}

SelfCollisionResult CollisionChecker::selfClearance(const Eigen::VectorXd& q_full, const Vector7& q_arm,
                                                    double cap) const {
  Eigen::VectorXd q = q_full;
  model_.setArm(q, q_arm);
  return self_->check(q, -std::numeric_limits<double>::infinity(), cap);
}

std::optional<std::string> CollisionChecker::checkSelfCollision(const Eigen::VectorXd& q_full,
                                                                const Vector7& q_arm) const {
  Eigen::VectorXd q = q_full;
  model_.setArm(q, q_arm);
  const SelfCollisionResult r = self_->check(q, self_margin_, kClearanceCap);
  if (r.clearance >= self_margin_) return std::nullopt;
  return describeSelfCollision(r);
}

std::optional<std::string> CollisionChecker::checkEnvironment(const Eigen::VectorXd& q_full,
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
    if (scene_->insideObstacle(p, 0.0, &what)) {
      std::ostringstream os;
      os << "パンが" << what << "に干渉 (" << p.transpose() << ")";
      return os.str();
    }
  }
  return std::nullopt;
}

std::optional<std::string> CollisionChecker::checkConfiguration(const Eigen::VectorXd& q_full,
                                                                const Vector7& q_arm) const {
  if (const auto self = checkSelfCollision(q_full, q_arm)) return "自己干渉: " + *self;
  return checkEnvironment(q_full, q_arm);
}

std::optional<std::string> CollisionChecker::checkSelfTrajectory(const SampledTrajectory& traj,
                                                                 const Eigen::VectorXd& q_full) const {
  const auto& pts = traj.points;
  const size_t n = pts.size();
  // Joint path length up to each sample (L1 norm: every point of the arm moves at most
  // reach x sum |dq_i| for a motion of the arm joints).
  std::vector<double> length(n, 0.0);
  for (size_t i = 1; i < n; ++i) length[i] = length[i - 1] + (pts[i] - pts[i - 1]).cwiseAbs().sum();
  const double reach = self_->movingReach();

  std::vector<SelfCollisionResult> cache(n);
  std::vector<bool> done(n, false);
  const auto at = [&](size_t k) -> const SelfCollisionResult& {
    if (!done[k]) {
      cache[k] = selfClearance(q_full, pts[k], kClearanceCap);
      done[k] = true;
    }
    return cache[k];
  };
  const SelfCollisionResult& first = at(0);
  if (first.clearance < 0.0) return "開始姿勢が自己干渉: " + describeSelfCollision(first);
  const SelfCollisionResult& last = at(n - 1);
  if (last.clearance < 0.0) return "終了姿勢が自己干渉: " + describeSelfCollision(last);
  // Starting / ending closer than the margin is tolerated, but the motion must not get closer.
  const double limit = std::min({self_margin_, first.clearance, last.clearance}) - 1e-4;

  std::optional<std::string> error;
  const auto fail = [&](const SelfCollisionResult& r, const std::string& where) {
    error = "自己干渉: " + describeSelfCollision(r) + " (" + where + ")";
    return false;
  };
  // Linear interpolation between two consecutive samples (what the servo loop commands).
  std::function<bool(const Vector7&, const Vector7&, double, double, int)> between =
      [&](const Vector7& a, const Vector7& b, double ca, double cb, int depth) {
        const double sweep = reach * (b - a).cwiseAbs().sum();
        if (0.5 * (ca + cb - sweep) >= limit) return true;
        const Vector7 mid = 0.5 * (a + b);
        const SelfCollisionResult rm = selfClearance(q_full, mid, kClearanceCap);
        if (rm.clearance < limit) return fail(rm, "サンプル間");
        if (depth >= 12) return fail(rm, "サンプル間を確認しきれません");
        return between(a, mid, ca, rm.clearance, depth + 1) && between(mid, b, rm.clearance, cb, depth + 1);
      };
  std::function<bool(size_t, size_t)> segment = [&](size_t a, size_t b) {
    const SelfCollisionResult& ra = at(a);
    if (ra.clearance < limit) return fail(ra, "sample " + std::to_string(a));
    const SelfCollisionResult& rb = at(b);
    if (rb.clearance < limit) return fail(rb, "sample " + std::to_string(b));
    const double sweep = reach * (length[b] - length[a]);
    if (0.5 * (ra.clearance + rb.clearance - sweep) >= limit) return true;
    if (b - a == 1) return between(pts[a], pts[b], ra.clearance, rb.clearance, 0);
    const size_t mid = a + (b - a) / 2;
    return segment(a, mid) && segment(mid, b);
  };
  if (n == 1 || segment(0, n - 1)) return std::nullopt;
  return error;
}

std::optional<std::string> CollisionChecker::checkTrajectory(const SampledTrajectory& traj,
                                                             const Eigen::VectorXd& q_full, int stride) const {
  const size_t n = traj.points.size();
  if (n == 0) return std::nullopt;
  if (auto self = checkSelfTrajectory(traj, q_full)) return self;
  // Environment contact at the start may be intentional, e.g. just above the toaster: samples are
  // ignored until the first collision-free one, after which everything must be free.
  bool free_seen = !checkEnvironment(q_full, traj.points.front()).has_value();
  const size_t step = static_cast<size_t>(std::max(1, stride));
  for (size_t i = 0; i < n; i += step) {
    auto err = checkEnvironment(q_full, traj.points[i]);
    if (!err) {
      free_seen = true;
    } else if (free_seen) {
      return err;
    }
  }
  return checkEnvironment(q_full, traj.points.back());
}

}  // namespace g2
