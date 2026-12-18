// The task: find the bun with the head and left-wrist cameras, grasp it with the left arm, put it
// into the toaster and return to the initial pose.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/gripper_mapping.hpp"
#include "g2/core/ik_solver.hpp"
#include "g2/core/robot_model.hpp"
#include "g2/core/trajectory.hpp"
#include "g2/perception/bun_detector.hpp"
#include "g2/perception/grasp_planner.hpp"
#include "g2/robot/robot_interface.hpp"
#include "g2/task/collision_checker.hpp"
#include "g2/task/motion_executor.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace g2 {

enum class TaskStage {
  kSetup,
  kDetectHead,
  kPlan,
  kMoveToPregrasp,
  kRefineWrist,
  kApproach,
  kGrasp,
  kLift,
  kMoveToPreplace,
  kInsert,
  kRelease,
  kRetreat,
  kReturnHome,
  kDone,
};
const char* stageName(TaskStage stage);

struct TaskResult {
  bool success = false;
  TaskStage stage = TaskStage::kSetup;  // last stage reached (failed stage when !success)
  std::string error;
  bool holding_bun = false;              // true if the task stopped with the bun in the gripper
  std::optional<BunDetection> head_detection;
  std::optional<BunDetection> wrist_detection;
  std::optional<BunDetection> used_detection;
  double duration = 0.0;  // robot clock [s]
};

struct TaskOptions {
  bool use_wrist_camera = true;
};

class BreadToToasterTask {
 public:
  BreadToToasterTask(RobotInterface& robot, const AppConfig& config, TaskOptions options = {});
  ~BreadToToasterTask();

  TaskResult run();

  const RobotModel& model() const { return *model_; }

 private:
  struct Failure {
    std::string message;
  };

  bool setup(std::string* error);
  std::optional<BunDetection> detect(CameraId camera, std::string* error);
  std::optional<Vector7> solveIk(const Pose& target, const Vector7& reference, std::string* error) const;
  // Joint-space move that avoids the toaster/table (may lift the hand first, come down last or
  // pass through `route` waypoints). `used` receives the intermediate waypoints of the executed path.
  ExecResult moveJoint(const Vector7& goal, const MotionOptions& options = {},
                       std::vector<Vector7>* used = nullptr, const std::vector<Vector7>* route = nullptr);
  // Straight TCP line, collision-checked before execution.
  ExecResult moveLinear(const Pose& goal, const MotionOptions& options = {});
  std::optional<SampledTrajectory> planLinear(const Vector7& start, const Pose& goal, std::string* error) const;
  ExecResult moveGripper(double opening);
  double gripperOpening();
  Pose currentTcp() const;
  ExecResult abortToHome();

  RobotInterface& robot_;
  AppConfig config_;
  TaskOptions options_;
  std::unique_ptr<RobotModel> model_;
  std::unique_ptr<IkSolver> ik_;
  std::unique_ptr<MotionExecutor> executor_;
  std::unique_ptr<CollisionChecker> checker_;
  GripperMapping mapping_;
  BunDetector detector_;
  GraspPlanner planner_;
  JointMoveLimits joint_limits_;
  CartesianMoveOptions cartesian_;
  Vector7 home_ = Vector7::Zero();
};

}  // namespace g2
