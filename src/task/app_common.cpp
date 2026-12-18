#include "g2/task/app_common.hpp"

#include "g2/core/logging.hpp"

#include <cstdio>
#include <iostream>

#ifndef G2_DEFAULT_CONFIG
#define G2_DEFAULT_CONFIG "config/g2_bread_to_toaster.yaml"
#endif

namespace g2 {

std::string defaultConfigPath() { return G2_DEFAULT_CONFIG; }

bool parseArguments(int argc, char** argv, const std::string& program, const std::string& extra_help,
                    AppArguments& out) {
  out.config_path = defaultConfigPath();
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--help" || a == "-h") {
      std::cout << "使い方: " << program << " [オプション]\n"
                << "  --config PATH        設定ファイル (既定: " << defaultConfigPath() << ")\n"
                << "  --verbose            デバッグログを表示\n"
                << "  --no-wrist-camera    手先カメラによる補正を行わない\n"
                << extra_help;
      return false;
    }
    if (a == "--config") {
      if (i + 1 >= argc) {
        std::cerr << "--config にはパスが必要です\n";
        return false;
      }
      out.config_path = argv[++i];
    } else if (a == "--verbose") {
      out.verbose = true;
    } else if (a == "--no-wrist-camera") {
      out.use_wrist_camera = false;
    } else {
      out.extra.push_back(a);
    }
  }
  if (out.verbose) setLogLevel(LogLevel::kDebug);
  return true;
}

int runTask(RobotInterface& robot, const AppConfig& config, const AppArguments& args, TaskResult* result_out) {
  TaskOptions options;
  options.use_wrist_camera = args.use_wrist_camera;
  BreadToToasterTask task(robot, config, options);
  const TaskResult result = task.run();
  if (result_out) *result_out = result;
  robot.disconnect();
  if (result.success) {
    G2_INFO("成功: パンをトースターに載せ、初期姿勢に戻りました");
    return 0;
  }
  G2_ERROR("失敗 (" << stageName(result.stage) << "): " << result.error);
  if (result.holding_bun) G2_ERROR("パンを把持したまま停止しています。安全を確認してから手動で対応してください");
  return 1;
}

}  // namespace g2
