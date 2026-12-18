// Runs the bread-to-toaster task on the real G2 through GDK 4.2.5 (hybrid deployment).
#include "g2/core/config.hpp"
#include "g2/core/logging.hpp"
#include "g2/robot/gdk_robot.hpp"
#include "g2/task/app_common.hpp"

#include <exception>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
  using namespace g2;
  AppArguments args;
  const std::string help = "  --yes                確認プロンプトを省略する\n";
  if (!parseArguments(argc, argv, "g2_bread_to_toaster_gdk", help, args)) return 0;
  bool confirmed = false;
  for (const auto& a : args.extra) {
    if (a == "--yes") {
      confirmed = true;
    } else {
      G2_ERROR("不明な引数: " << a);
      return 2;
    }
  }
  try {
    const AppConfig config = loadConfig(args.config_path);
    if (!confirmed) {
      std::cout << "実機の左腕が動きます。周囲の安全を確認し、非常停止ボタンを手元に用意してください。\n"
                << "トースターの扉は開いた状態にしてください。開始しますか? [y/N] " << std::flush;
      std::string answer;
      std::getline(std::cin, answer);
      if (answer != "y" && answer != "Y") {
        std::cout << "中止しました\n";
        return 0;
      }
    }
    GdkRobot robot(config);
    return runTask(robot, config, args);
  } catch (const std::exception& e) {
    G2_ERROR("エラー: " << e.what());
    return 2;
  }
}
