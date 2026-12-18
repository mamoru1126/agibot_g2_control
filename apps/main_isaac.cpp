// Runs the bread-to-toaster task against Isaac Sim (sim/isaac/run_g2_toaster_scene.py) over ROS 2.
#include "g2/core/config.hpp"
#include "g2/core/logging.hpp"
#include "g2/robot/isaac_sim_robot.hpp"
#include "g2/task/app_common.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <vector>

int main(int argc, char** argv) {
  using namespace g2;
  rclcpp::init(argc, argv);
  // ROS arguments (--ros-args ...) are removed before our own parsing.
  const std::vector<std::string> args_no_ros = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char*> cargs;
  for (const auto& a : args_no_ros) cargs.push_back(const_cast<char*>(a.c_str()));
  AppArguments args;
  if (!parseArguments(static_cast<int>(cargs.size()), cargs.data(), "g2_bread_to_toaster_isaac", "", args)) {
    rclcpp::shutdown();
    return 0;
  }
  int code = 2;
  try {
    const AppConfig config = loadConfig(args.config_path);
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    auto node = std::make_shared<rclcpp::Node>("g2_bread_to_toaster", options);
    IsaacSimRobot robot(config, node);
    code = runTask(robot, config, args);
  } catch (const std::exception& e) {
    G2_ERROR("エラー: " << e.what());
  }
  rclcpp::shutdown();
  return code;
}
