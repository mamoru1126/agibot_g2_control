#include "test_utils.hpp"

#include "g2/core/logging.hpp"

#ifndef G2_SOURCE_DIR
#error "G2_SOURCE_DIR must be defined"
#endif

namespace g2::test {

std::string repoPath(const std::string& relative) { return std::string(G2_SOURCE_DIR) + "/" + relative; }

AppConfig loadDefaultConfig() {
  setLogLevel(LogLevel::kWarn);
  return loadConfig(repoPath("config/g2_bread_to_toaster.yaml"));
}

RobotModelOptions modelOptions(const AppConfig& config) {
  RobotModelOptions o;
  o.urdf_path = config.robot.urdf_path;
  o.tcp_frame = config.robot.tcp_frame;
  o.tcp_parent_frame = config.robot.tcp_parent_frame;
  o.tcp_offset = config.robot.tcp_offset;
  o.keep_joints = config.robot.model_joints;
  return o;
}

Eigen::VectorXd initialConfiguration(const RobotModel& model, const AppConfig& config) {
  Eigen::VectorXd q = model.neutralConfiguration();
  model.setNamed(q, config.scene.initial_joints);
  return q;
}

}  // namespace g2::test
