// Command-line handling shared by the mock, Isaac Sim and GDK executables.
#pragma once

#include "g2/core/config.hpp"
#include "g2/robot/robot_interface.hpp"
#include "g2/task/bread_to_toaster_task.hpp"

#include <string>
#include <vector>

namespace g2 {

struct AppArguments {
  std::string config_path;
  bool verbose = false;
  bool use_wrist_camera = true;
  std::vector<std::string> extra;  // backend-specific arguments
};

std::string defaultConfigPath();

// Parses --config, --verbose, --no-wrist-camera, --help. Unknown arguments go to `extra`.
// Returns false if the program should exit (help printed or bad arguments).
bool parseArguments(int argc, char** argv, const std::string& program, const std::string& extra_help,
                    AppArguments& out);

// Runs the task and prints a summary. Returns the process exit code.
int runTask(RobotInterface& robot, const AppConfig& config, const AppArguments& args, TaskResult* result = nullptr);

}  // namespace g2
