#include "g2/task/bread_to_toaster_task.hpp"

#include "g2/core/geometry.hpp"
#include "g2/core/logging.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <sstream>
#include <utility>

namespace g2 {
namespace {

std::string fmt(const Eigen::Vector3d& v) {
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(3);
  os << "(" << v.x() << ", " << v.y() << ", " << v.z() << ")";
  return os.str();
}

}  // namespace

const char* stageName(TaskStage stage) {
  switch (stage) {
    case TaskStage::kSetup:
      return "初期化";
    case TaskStage::kDetectHead:
      return "頭カメラでパン検出";
    case TaskStage::kPlan:
      return "把持・載置計画";
    case TaskStage::kMoveToPregrasp:
      return "把持前姿勢へ移動";
    case TaskStage::kRefineWrist:
      return "手先カメラで位置補正";
    case TaskStage::kApproach:
      return "アプローチ";
    case TaskStage::kGrasp:
      return "把持";
    case TaskStage::kLift:
      return "持ち上げ";
    case TaskStage::kMoveToPreplace:
      return "トースター前へ移動";
    case TaskStage::kInsert:
      return "トースターへ挿入";
    case TaskStage::kRelease:
      return "リリース";
    case TaskStage::kRetreat:
      return "退避";
    case TaskStage::kReturnHome:
      return "初期姿勢へ復帰";
    case TaskStage::kDone:
      return "完了";
  }
  return "?";
}

BreadToToasterTask::BreadToToasterTask(RobotInterface& robot, const AppConfig& config, TaskOptions options)
    : robot_(robot),
      config_(config),
      options_(options),
      mapping_(config.gripper),
      detector_(config.bun),
      planner_(config.task, config.gripper, config.toaster) {
  RobotModelOptions mo;
  mo.urdf_path = config.robot.urdf_path;
  mo.tcp_frame = config.robot.tcp_frame;
  mo.tcp_parent_frame = config.robot.tcp_parent_frame;
  mo.tcp_offset = config.robot.tcp_offset;
  mo.keep_joints =
      config.robot.model_joints.empty() ? RobotModel::defaultKeepJoints() : config.robot.model_joints;
  for (const auto& name : RobotModel::defaultKeepJoints()) {
    if (std::find(mo.keep_joints.begin(), mo.keep_joints.end(), name) == mo.keep_joints.end()) {
      mo.keep_joints.push_back(name);
    }
  }
  mo.lock_values = config.scene.initial_joints;
  model_ = std::make_unique<RobotModel>(mo);
  IkOptions io;
  io.limit_margin = config.robot.joint_limit_margin;
  ik_ = std::make_unique<IkSolver>(*model_, io);
  executor_ = std::make_unique<MotionExecutor>(robot_, *model_, config_);
  checker_ = std::make_unique<CollisionChecker>(*model_, config_);
  joint_limits_.max_velocity = config.robot.max_joint_velocity;
  joint_limits_.max_acceleration = config.robot.max_joint_acceleration;
  joint_limits_.min_duration = 0.5;
  cartesian_.linear_speed = config.task.linear_speed;
  cartesian_.angular_speed = config.task.angular_speed;
  cartesian_.limits = joint_limits_;
  cartesian_.max_joint_step = 0.05;
}

BreadToToasterTask::~BreadToToasterTask() = default;

bool BreadToToasterTask::setup(std::string* error) {
  if (const auto limits = robot_.leftArmLimits()) {
    model_->restrictArmLimits(limits->first, limits->second);
  }
  if (!executor_->initialize(error)) return false;
  {
    const SelfCollisionResult self = checker_->selfClearance(executor_->modelConfiguration(), executor_->armPosition());
    if (self.clearance < 0.0) {
      *error = "初期姿勢が自己干渉: " + describeSelfCollision(self);
      return false;
    }
    if (self.clearance < checker_->selfMargin()) {
      G2_WARN("初期姿勢が体に近い状態です (" << describeSelfCollision(self) << ")。この姿勢より近づく動作はしません");
    }
  }
  if (!robot_.setControlMode(ControlMode::kJointImpedance)) {
    *error = "関節インピーダンスモード (3) に切り替えられません";
    return false;
  }
  if (!robot_.setJointImpedance(config_.robot.impedance_kp)) {
    *error = "インピーダンスゲインを設定できません";
    return false;
  }
  if (!robot_.setPayload(0.0, Eigen::Vector3d::Zero())) G2_WARN("ペイロードのリセットに失敗しました");
  model_->clearPayload();

  home_ = config_.robot.home_from_current ? executor_->armPosition() : config_.robot.home_joints;
  if (!config_.robot.home_from_current) {
    G2_INFO("設定ファイルの初期姿勢へ移動します");
    const ExecResult r = moveJoint(home_);
    if (!r.ok) {
      *error = r.error;
      return false;
    }
  }
  G2_INFO("グリッパーを開きます");
  if (!robot_.commandGripper(mapping_.openingToPosition(mapping_.maxOpening()),
                             config_.gripper.velocity)) {
    *error = "グリッパー指令に失敗しました";
    return false;
  }
  const ExecResult gripper_settle = executor_->hold(config_.gripper.move_time, true);
  if (!gripper_settle.ok) {
    *error = gripper_settle.error;
    return false;
  }
  // Capture the stationary torque baseline after the arm and gripper are settled.
  // This is a bias calibration, not a relaxation of the contact-torque safety limit.
  const ExecResult settled = executor_->hold(0.5, true);
  if (!settled.ok) {
    *error = settled.error;
    return false;
  }
  executor_->torqueEstimator().captureBias();
  return true;
}

std::optional<Vector7> BreadToToasterTask::solveIk(const Pose& target, const Vector7& reference,
                                                   std::string* error) const {
  const Eigen::VectorXd q_full = executor_->modelConfiguration();
  const IkResult r = ik_->solve(target, q_full, reference);
  if (!r.success) {
    if (error) {
      std::ostringstream os;
      os << "IK が解けません: 目標 " << fmt(target.translation()) << " (位置誤差 " << r.position_error
         << " m, 姿勢誤差 " << r.rotation_error << " rad)";
      *error = os.str();
    }
    return std::nullopt;
  }
  const auto collision = checker_->checkSelfCollision(q_full, r.q);
  if (!collision) return r.q;

  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const Vector7 lower = ik_->lowerBound();
  const Vector7 upper = ik_->upperBound();
  std::optional<Vector7> best;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int attempt = 0; attempt < 80; ++attempt) {
    Vector7 seed;
    for (int i = 0; i < kArmDof; ++i) seed[i] = lower[i] + unit(rng) * (upper[i] - lower[i]);
    const IkResult candidate = ik_->solveFrom(target, q_full, seed, ik_->options().max_iterations);
    if (!candidate.success || checker_->checkSelfCollision(q_full, candidate.q)) continue;
    const double distance = (candidate.q - reference).norm();
    if (distance < best_distance) {
      best = candidate.q;
      best_distance = distance;
    }
  }
  if (best) return best;
  if (error) {
    *error = "自己干渉しない IK 解が見つかりません (探索候補 80): " + *collision;
  }
  return std::nullopt;
}

std::optional<SampledTrajectory> BreadToToasterTask::planLinear(const Vector7& start, const Pose& goal,
                                                                std::string* error) const {
  const Eigen::VectorXd q_full = executor_->modelConfiguration();
  CartesianPlanResult plan = planCartesianLine(*model_, *ik_, q_full, start, goal, cartesian_, executor_->servoPeriod());
  if (!plan.success) {
    if (error) *error = "直線軌道を計画できません: " + plan.error;
    return std::nullopt;
  }
  if (auto collision = checker_->checkTrajectory(plan.trajectory, q_full)) {
    if (error) *error = "直線軌道が干渉します: " + *collision;
    return std::nullopt;
  }
  return std::move(plan.trajectory);
}

std::optional<BreadToToasterTask::JointPath> BreadToToasterTask::planJoint(const Vector7& start,
                                                                         const Vector7& goal_in,
                                                                         const std::vector<Vector7>* route,
                                                                         std::string* error) const {
  const Eigen::VectorXd q_full = executor_->modelConfiguration();
  const double dt = executor_->servoPeriod();
  const Vector7 goal = ik_->clampToLimits(goal_in);
  {
    const SelfCollisionResult self = checker_->selfClearance(q_full, goal);
    if (self.clearance < 0.0) {
      if (error) *error = "目標姿勢が自己干渉: " + describeSelfCollision(self);
      return std::nullopt;
    }
  }
  const auto tcpOf = [&](const Vector7& q) {
    Eigen::VectorXd qf = q_full;
    model_->setArm(qf, q);
    return model_->tcpPose(qf);
  };
  const auto joint = [&](const Vector7& a, const Vector7& b) { return planJointMove(a, b, joint_limits_, dt); };
  const double lift = config_.task.via_height;

  std::string last_error;
  const auto checked = [&](const SampledTrajectory& t) {
    if (auto e = checker_->checkTrajectory(t, q_full)) {
      last_error = *e;
      return false;
    }
    return true;
  };

  std::vector<std::vector<SampledTrajectory>> candidates;
  std::vector<std::vector<Vector7>> waypoints;  // intermediate configurations of each candidate
  // 1. Direct joint move.
  candidates.push_back({joint(start, goal)});
  waypoints.push_back({});
  // 2. Lift the hand first.
  Pose up_start = tcpOf(start);
  up_start.translation().z() += lift;
  std::string err;
  const auto lift_seg = planLinear(start, up_start, &err);
  if (lift_seg) {
    candidates.push_back({*lift_seg, joint(lift_seg->goal(), goal)});
    waypoints.push_back({lift_seg->goal()});
  } else {
    G2_DEBUG("持ち上げ経由の候補を作れません: " << err);
  }
  // 3./4. Arrive from above the goal.
  Pose up_goal = tcpOf(goal);
  up_goal.translation().z() += lift;
  const IkResult above = ik_->solve(up_goal, q_full, goal);
  if (above.success) {
    CartesianPlanResult down = planCartesianLine(*model_, *ik_, q_full, above.q, tcpOf(goal), cartesian_, dt);
    if (down.success) {
      candidates.push_back({joint(start, above.q), down.trajectory});
      waypoints.push_back({above.q});
      if (lift_seg) {
        candidates.push_back({*lift_seg, joint(lift_seg->goal(), above.q), down.trajectory});
        waypoints.push_back({lift_seg->goal(), above.q});
      }
    } else {
      G2_DEBUG("目標の上から下ろす候補を作れません: " << down.error);
    }
  } else {
    G2_DEBUG("目標の上の姿勢の IK が解けません");
  }
  // 5. Joint move repaired by lifting the hand wherever it would collide (recursive).
  std::function<bool(const Vector7&, const Vector7&, int, std::vector<SampledTrajectory>&, std::vector<Vector7>&)> repair;
  repair = [&](const Vector7& a, const Vector7& b, int depth, std::vector<SampledTrajectory>& segs,
               std::vector<Vector7>& wps) -> bool {
    SampledTrajectory t = joint(a, b);
    size_t bad = t.points.size();
    for (size_t i = 0; i < t.points.size(); i += 3) {
      if (checker_->checkConfiguration(q_full, t.points[i])) {
        bad = i;
        break;
      }
    }
    if (bad == t.points.size()) {
      segs.push_back(std::move(t));
      return true;
    }
    if (depth >= 3 || bad == 0) return false;
    Pose lifted = tcpOf(t.points[bad]);
    lifted.translation().z() += lift;
    const IkResult w = ik_->solve(lifted, q_full, t.points[bad]);
    if (!w.success) return false;
    if (!repair(a, w.q, depth + 1, segs, wps)) return false;
    wps.push_back(w.q);
    return repair(w.q, b, depth + 1, segs, wps);
  };
  // Starting points for the repaired joint move: the start, the lifted start and the lifted start
  // pulled back towards the robot.
  std::vector<std::pair<std::vector<SampledTrajectory>, std::vector<Vector7>>> prefixes;
  prefixes.push_back({{}, {}});
  if (lift_seg) {
    prefixes.push_back({{*lift_seg}, {lift_seg->goal()}});
    // After lifting: shift sideways to the goal's y, move above the goal, or pull back towards the
    // robot (keeping the lifted height and orientation).
    const Eigen::Vector3d goal_p = tcpOf(goal).translation();
    std::vector<Eigen::Vector3d> shifts;
    shifts.emplace_back(up_start.translation().x(), goal_p.y(), up_start.translation().z());
    shifts.emplace_back(goal_p.x(), goal_p.y(), up_start.translation().z());
    shifts.emplace_back(std::min(up_start.translation().x(), config_.task.yaw_origin.x() + 0.2),
                        up_start.translation().y(), up_start.translation().z());
    for (const auto& p : shifts) {
      if ((p - up_start.translation()).norm() < 0.02) continue;
      Pose shifted = up_start;
      shifted.translation() = p;
      std::string shift_err;
      if (const auto seg = planLinear(lift_seg->goal(), shifted, &shift_err)) {
        prefixes.push_back({{*lift_seg, *seg}, {lift_seg->goal(), seg->goal()}});
      } else {
        G2_DEBUG("持ち上げ後の水平移動 (" << p.transpose() << ") を計画できません: " << shift_err);
      }
    }
  }
  for (auto& [segs, wps] : prefixes) {
    const Vector7 from = segs.empty() ? start : segs.back().goal();
    std::vector<SampledTrajectory> s2 = segs;
    std::vector<Vector7> w2 = wps;
    if (repair(from, goal, 0, s2, w2)) {
      candidates.push_back(s2);
      waypoints.push_back(w2);
    } else {
      G2_DEBUG("経由点の自動挿入に失敗 (前置区間 " << segs.size() << ")");
    }
  }
  // 6. Through the given route (e.g. the reversed outbound path).
  if (route && !route->empty()) {
    std::vector<SampledTrajectory> segs;
    Vector7 from = start;
    for (const auto& w : *route) {
      segs.push_back(joint(from, w));
      from = w;
    }
    segs.push_back(joint(from, goal));
    candidates.push_back(segs);
    waypoints.push_back(*route);
  }

  // 7. Last resort: random intermediate configurations (deterministic seed).
  const auto randomSearch = [&]() -> bool {
    std::mt19937 rng(12345);
    std::normal_distribution<double> noise(0.0, 0.6);
    const Vector7 lo = ik_->lowerBound();
    const Vector7 hi = ik_->upperBound();
    const Vector7 from = lift_seg ? lift_seg->goal() : start;
    for (int i = 0; i < 80; ++i) {
      Vector7 w = 0.5 * (from + goal);
      for (int j = 0; j < kArmDof; ++j) w[j] += noise(rng);
      w = w.cwiseMax(lo).cwiseMin(hi);
      if (checker_->checkConfiguration(q_full, w)) continue;
      const SampledTrajectory a = joint(from, w);
      const SampledTrajectory b = joint(w, goal);
      if (checker_->checkTrajectory(a, q_full) || checker_->checkTrajectory(b, q_full)) continue;
      std::vector<SampledTrajectory> segs;
      std::vector<Vector7> wps;
      if (lift_seg) {
        segs.push_back(*lift_seg);
        wps.push_back(lift_seg->goal());
      }
      segs.push_back(a);
      segs.push_back(b);
      wps.push_back(w);
      candidates.push_back(segs);
      waypoints.push_back(wps);
      return true;
    }
    return false;
  };

  for (size_t c = 0; c <= candidates.size(); ++c) {
    if (c == candidates.size()) {
      // All structured candidates failed: try the random search once.
      if (!randomSearch()) break;
    }
    bool ok = true;
    for (const auto& seg : candidates[c]) {
      if (!checked(seg)) {
        ok = false;
        break;
      }
    }
    if (!ok) {
      G2_DEBUG("関節移動の候補 " << c + 1 << " は干渉: " << last_error);
      continue;
    }
    if (c > 0) G2_DEBUG("干渉を避けるため経由点を使います (候補 " << c + 1 << ")");
    return JointPath{candidates[c], waypoints[c]};
  }
  if (error) *error = "干渉しない関節移動が見つかりません: " + last_error;
  return std::nullopt;
}

ExecResult BreadToToasterTask::moveJoint(const Vector7& goal, const MotionOptions& options,
                                         std::vector<Vector7>* used, const std::vector<Vector7>* route) {
  std::string err;
  const auto path = planJoint(executor_->lastCommand(), goal, route, &err);
  if (!path) return ExecResult::failure(err);
  if (!path->waypoints.empty()) G2_INFO("干渉を避けるため経由点 " << path->waypoints.size() << " 個を通って移動します");
  if (used) *used = path->waypoints;
  for (size_t i = 0; i < path->segments.size(); ++i) {
    MotionOptions o = options;
    o.settle = options.settle && i + 1 == path->segments.size();
    const ExecResult r = executor_->execute(path->segments[i], o);
    if (!r.ok) return r;
  }
  return {};
}

bool BreadToToasterTask::dryRun(const GraspPlan& grasp, const PlacePlan& place, const BunDetection& bun,
                                Vector7* q_via, std::string* error) {
  struct ClearBun {
    CollisionChecker* c;
    ~ClearBun() { c->clearCarriedBun(); }
  } clear_bun{checker_.get()};
  const auto step = [&](const char* name, const std::string& why) {
    if (error) *error = std::string(name) + ": " + why;
    return false;
  };
  std::string err;
  // Outbound joint move to the first key pose.
  const auto via = solveIk(grasp.via, home_, &err);
  if (!via) return step("把持経由姿勢", err);
  const auto outbound = planJoint(home_, *via, nullptr, &err);
  if (!outbound) return step("把持経由姿勢への移動", err);
  std::vector<Vector7> route = outbound->waypoints;
  route.push_back(*via);
  Vector7 q = *via;
  const auto linear = [&](const char* name, const Pose& goal) {
    const auto t = planLinear(q, goal, &err);
    if (!t) return step(name, err);
    q = t->goal();
    return true;
  };
  if (!linear("把持前姿勢", grasp.pregrasp) || !linear("把持姿勢", grasp.grasp)) return false;
  BunGeometry carried;
  carried.diameter = bun.diameter;
  carried.height = bun.height;
  carried.bottom = bun.bottomCenter();
  checker_->setCarriedBun(carried, grasp.grasp);
  if (!linear("持ち上げ姿勢", grasp.lift)) return false;
  if (!linear("トースター前姿勢", place.preplace)) {
    const auto q_pre = solveIk(place.preplace, q, &err);
    if (!q_pre) return step("トースター前姿勢", err);
    const auto transfer = planJoint(q, *q_pre, nullptr, &err);
    if (!transfer) return step("トースター前への移動", err);
    q = *q_pre;
  }
  if (!linear("挿入姿勢", place.place) || !linear("載置姿勢", place.lowered)) return false;
  checker_->clearCarriedBun();
  if (!linear("退避姿勢", place.retreat)) return false;
  if (config_.task.retreat_up > 0.0 && !linear("退避後姿勢", place.retreat_up)) return false;
  if (config_.task.return_home) {
    const std::vector<Vector7> back(route.rbegin(), route.rend());
    if (!planJoint(q, home_, &back, &err)) return step("初期姿勢への移動", err);
  }
  if (q_via) *q_via = *via;
  return true;
}

ExecResult BreadToToasterTask::moveLinear(const Pose& goal, const MotionOptions& options) {
  std::string err;
  const auto traj = planLinear(executor_->lastCommand(), goal, &err);
  if (!traj) return ExecResult::failure(err);
  return executor_->execute(*traj, options);
}

ExecResult BreadToToasterTask::moveGripper(double opening) {
  const double pos = mapping_.openingToPosition(opening);
  if (!robot_.commandGripper(pos, config_.gripper.velocity)) return ExecResult::failure("グリッパー指令に失敗しました");
  return executor_->hold(config_.gripper.move_time);
}

double BreadToToasterTask::gripperOpening() {
  GripperState g;
  if (!robot_.readGripper(g) || !g.valid) return -1.0;
  return mapping_.positionToOpening(g.position);
}

Pose BreadToToasterTask::currentTcp() const { return model_->tcpPose(executor_->modelConfiguration()); }

std::optional<BunDetection> BreadToToasterTask::detect(CameraId camera, std::string* error) {
  std::string reason;
  for (int attempt = 1; attempt <= std::max(1, config_.task.max_detection_attempts); ++attempt) {
    const ExecResult r = executor_->hold(0.3);
    if (!r.ok) {
      *error = r.error;
      return std::nullopt;
    }
    RgbdFrame frame;
    if (!robot_.captureRgbd(camera, frame, 5.0)) {
      reason = std::string(cameraName(camera)) + " カメラの画像を取得できません";
      G2_WARN(reason << " (試行 " << attempt << ")");
      continue;
    }
    executor_->refreshState();
    const CameraMount mount = robot_.cameraMount(camera);
    const Pose base_T_optical = model_->framePose(executor_->modelConfiguration(), mount.parent_frame) * mount.parent_T_optical;
    if (auto det = detector_.detect(frame, base_T_optical, &reason)) return det;
    G2_WARN(cameraName(camera) << " カメラでパンを検出できません: " << reason << " (試行 " << attempt << ")");
  }
  *error = std::string(cameraName(camera)) + " カメラでパンを検出できませんでした: " + reason;
  return std::nullopt;
}

ExecResult BreadToToasterTask::abortToHome() {
  G2_WARN("初期姿勢へ戻ります");
  Pose up = currentTcp();
  up.translation().z() += 0.08;
  ExecResult r = moveLinear(up);
  if (!r.ok) G2_WARN("上方への退避に失敗しました: " << r.error);
  return moveJoint(home_);
}

TaskResult BreadToToasterTask::run() {
  TaskResult result;
  std::string err;
  const auto fail = [&](TaskStage stage, const std::string& message) {
    result.success = false;
    result.stage = stage;
    result.error = message;
    G2_ERROR("[" << stageName(stage) << "] 失敗: " << message);
    return result;
  };
  const auto stage = [&](TaskStage s) {
    result.stage = s;
    G2_INFO("=== " << stageName(s) << " ===");
  };

  stage(TaskStage::kSetup);
  if (!robot_.connect(&err)) return fail(TaskStage::kSetup, "ロボットに接続できません: " + err);
  const double t0 = robot_.now();
  if (!setup(&err)) return fail(TaskStage::kSetup, err);

  // ------------------------------------------------------------------ head camera
  stage(TaskStage::kDetectHead);
  result.head_detection = detect(CameraId::kHead, &err);
  if (!result.head_detection) return fail(TaskStage::kDetectHead, err);
  BunDetection bun = *result.head_detection;
  checker_->setTableHeight(bun.table_z);
  G2_INFO("頭カメラ: パン中心 " << fmt(bun.center) << ", 直径 " << bun.diameter << " m, 高さ " << bun.height
                              << " m, テーブル高さ " << bun.table_z << " m");

  // ------------------------------------------------------------------ plan (dry run of every motion)
  stage(TaskStage::kPlan);
  std::vector<PlacePlan> places;
  std::string place_err;
  for (const double lateral : config_.task.place_lateral_offsets) {
    for (const double yaw_offset : config_.task.place_yaw_offsets) {
      if (auto p = planner_.planPlace(bun, yaw_offset, lateral, &place_err)) places.push_back(*p);
    }
  }
  if (places.empty()) return fail(TaskStage::kPlan, place_err);
  std::optional<GraspPlan> grasp;
  std::optional<PlacePlan> place;
  std::optional<Vector7> q_via;
  {
    const double nominal = planner_.yawFor(bun);
    std::string reason = "no candidate";
    int tried = 0;
    for (const double dyaw : {0.0, 0.3, -0.3, 0.6, -0.6}) {
      const double yaw = std::clamp(nominal + dyaw, -config_.task.approach_yaw_limit - 0.3,
                                    config_.task.approach_yaw_limit + 0.3);
      if (dyaw != 0.0 && std::abs(yaw - nominal) < 1e-6) continue;
      auto candidate = planner_.planGrasp(bun, yaw, &err);
      if (!candidate) {
        reason = err;
        continue;
      }
      for (const auto& p : places) {
        ++tried;
        Vector7 via;
        if (dryRun(*candidate, p, bun, &via, &err)) {
          grasp = candidate;
          place = p;
          q_via = via;
          break;
        }
        reason = err;
        G2_DEBUG("把持方向 " << yaw << " rad / 差し込み (向き " << p.yaw_offset << " rad, 横 " << p.lateral
                             << " m): " << err);
      }
      if (grasp) break;
    }
    if (!grasp) {
      return fail(TaskStage::kPlan, "安全な動作計画が見つかりません (候補 " + std::to_string(tried) + " 組、最後の理由: " +
                                        reason + ")");
    }
    G2_INFO("計画: 把持方向 " << grasp->yaw << " rad, 差し込み向き " << place->yaw_offset << " rad, 横方向 "
                              << place->lateral << " m (全動作の干渉を確認済み)");
  }

  // ------------------------------------------------------------------ pre-grasp
  stage(TaskStage::kMoveToPregrasp);
  std::vector<Vector7> route;  // outbound waypoints, reused (reversed) to return home
  ExecResult r = moveJoint(*q_via, {}, &route);
  if (!r.ok) return fail(TaskStage::kMoveToPregrasp, r.error);
  route.push_back(*q_via);
  r = moveLinear(grasp->pregrasp);
  if (!r.ok) {
    abortToHome();
    return fail(TaskStage::kMoveToPregrasp, r.error);
  }

  // ------------------------------------------------------------------ wrist camera refinement
  result.used_detection = bun;
  if (options_.use_wrist_camera) {
    stage(TaskStage::kRefineWrist);
    std::string wrist_err;
    result.wrist_detection = detect(CameraId::kHandLeft, &wrist_err);
    if (result.wrist_detection) {
      const BunDetection& w = *result.wrist_detection;
      const double diff = (w.center.head<2>() - bun.center.head<2>()).norm();
      G2_INFO("手先カメラ: パン中心 " << fmt(w.center) << ", 直径 " << w.diameter << " m (頭カメラとの差 " << diff
                                    << " m)");
      if (diff <= config_.task.max_head_wrist_disagreement) {
        bun = w;
        result.used_detection = bun;
        auto refined = planner_.planGrasp(bun, grasp->yaw, &err);
        if (!refined) return fail(TaskStage::kRefineWrist, err);
        grasp = refined;
        r = moveLinear(grasp->pregrasp);
        if (!r.ok) {
          abortToHome();
          return fail(TaskStage::kRefineWrist, r.error);
        }
      } else {
        G2_WARN("頭カメラと手先カメラの推定値が大きく異なるため、頭カメラの結果を使います");
      }
    } else {
      G2_WARN("手先カメラでの補正をスキップします: " << wrist_err);
    }
  }

  // ------------------------------------------------------------------ approach + grasp
  stage(TaskStage::kApproach);
  r = moveGripper(grasp->open_width);
  if (r.ok) r = moveLinear(grasp->grasp);
  if (!r.ok) {
    abortToHome();
    return fail(TaskStage::kApproach, r.error);
  }

  stage(TaskStage::kGrasp);
  r = moveGripper(grasp->close_width);
  if (!r.ok) return fail(TaskStage::kGrasp, r.error);
  const double opening = gripperOpening();
  G2_INFO("グリッパー開き幅: 指令 " << grasp->close_width << " m, 計測 " << opening << " m");
  if (opening < grasp->close_width + config_.gripper.grasp_check_margin) {
    G2_WARN("パンを把持できていません。グリッパーを開いて退避します");
    moveGripper(mapping_.maxOpening());
    moveLinear(grasp->pregrasp);
    abortToHome();
    return fail(TaskStage::kGrasp, "把持の確認に失敗しました (グリッパーが閉じすぎています)");
  }
  result.holding_bun = true;
  {
    BunGeometry carried;
    carried.diameter = bun.diameter;
    carried.height = bun.height;
    carried.bottom = bun.bottomCenter();
    checker_->setCarriedBun(carried, currentTcp());
  }
  if (config_.task.set_payload) {
    const Pose tcp = currentTcp();
    const Eigen::Vector3d center = tcp.translation() + Eigen::Vector3d(0.0, 0.0, 0.5 * bun.height - grasp->tcp_height);
    const Pose flange = model_->framePose(executor_->modelConfiguration(), "arm_l_end_link");
    if (!robot_.setPayload(config_.task.bun_mass, flange.inverse() * center)) G2_WARN("ペイロード設定に失敗しました");
    model_->setPayload(config_.task.bun_mass, tcp.inverse() * center);
    r = executor_->hold(0.2);
    if (!r.ok) return fail(TaskStage::kGrasp, r.error);
  }

  // ------------------------------------------------------------------ lift + move to the toaster
  stage(TaskStage::kLift);
  r = moveLinear(grasp->lift);
  if (!r.ok) return fail(TaskStage::kLift, r.error);

  stage(TaskStage::kMoveToPreplace);
  r = moveLinear(place->preplace);
  if (!r.ok) {
    G2_WARN("直線移動に失敗したため関節空間で移動します: " << r.error);
    const auto q_pre = solveIk(place->preplace, executor_->lastCommand(), &err);
    if (!q_pre) return fail(TaskStage::kMoveToPreplace, err);
    r = moveJoint(*q_pre);
    if (!r.ok) return fail(TaskStage::kMoveToPreplace, r.error);
  }

  // ------------------------------------------------------------------ insert + lower
  stage(TaskStage::kInsert);
  r = executor_->hold(0.3);
  if (!r.ok) return fail(TaskStage::kInsert, r.error);
  executor_->torqueEstimator().captureBias();
  r = moveLinear(place->place);
  if (!r.ok) return fail(TaskStage::kInsert, r.error);
  MotionOptions contact;
  contact.contact_allowed = true;
  r = moveLinear(place->lowered, contact);
  if (!r.ok) return fail(TaskStage::kInsert, r.error);

  // ------------------------------------------------------------------ release
  stage(TaskStage::kRelease);
  r = moveGripper(mapping_.maxOpening());
  if (!r.ok) return fail(TaskStage::kRelease, r.error);
  result.holding_bun = false;
  checker_->clearCarriedBun();
  if (config_.task.set_payload) {
    robot_.setPayload(0.0, Eigen::Vector3d::Zero());
    model_->clearPayload();
  }

  // ------------------------------------------------------------------ retreat + home
  stage(TaskStage::kRetreat);
  r = moveLinear(place->retreat, contact);
  if (r.ok && config_.task.retreat_up > 0.0) r = moveLinear(place->retreat_up);
  if (!r.ok) return fail(TaskStage::kRetreat, r.error);
  executor_->torqueEstimator().clearBias();

  if (config_.task.return_home) {
    stage(TaskStage::kReturnHome);
    const std::vector<Vector7> back(route.rbegin(), route.rend());
    r = moveJoint(home_, {}, nullptr, &back);
    if (!r.ok) return fail(TaskStage::kReturnHome, r.error);
  }

  result.success = true;
  result.stage = TaskStage::kDone;
  result.duration = robot_.now() - t0;
  G2_INFO("タスク完了 (" << result.duration << " s)");
  return result;
}

}  // namespace g2
