// Helpers shared by the tests.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/robot_model.hpp"

#include <string>

namespace g2::test {

std::string repoPath(const std::string& relative);
// The configuration shipped in config/ (log level reduced to warnings).
AppConfig loadDefaultConfig();
RobotModelOptions modelOptions(const AppConfig& config);
// Model configuration of the scene's initial pose.
Eigen::VectorXd initialConfiguration(const RobotModel& model, const AppConfig& config);

}  // namespace g2::test
