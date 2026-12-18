// Runs the bread-to-toaster task against the in-process simulated G2 (no simulator required).
#include "g2/core/config.hpp"
#include "g2/core/logging.hpp"
#include "g2/robot/mock_robot.hpp"
#include "g2/task/app_common.hpp"

#include <exception>
#include <string>

int main(int argc, char** argv) {
  using namespace g2;
  AppArguments args;
  const std::string help =
      "  --bun-offset DX DY   パンの実際の位置を設定値からずらす [m] (検出の確認用)\n";
  if (!parseArguments(argc, argv, "g2_bread_to_toaster_mock", help, args)) return 0;
  try {
    const AppConfig config = loadConfig(args.config_path);
    MockRobotOptions options;
    for (size_t i = 0; i < args.extra.size(); ++i) {
      if (args.extra[i] == "--bun-offset" && i + 2 < args.extra.size()) {
        options.bun_offset = Eigen::Vector2d(std::stod(args.extra[i + 1]), std::stod(args.extra[i + 2]));
        i += 2;
      } else {
        G2_ERROR("不明な引数: " << args.extra[i]);
        return 2;
      }
    }
    MockRobot robot(config, options);
    int code = runTask(robot, config, args);
    const auto& bun = robot.bun();
    G2_INFO("モック: パン底面中心 (" << bun.bottom.x() << ", " << bun.bottom.y() << ", " << bun.bottom.z()
                                    << "), 網の上: " << (robot.bunOnRack() ? "はい" : "いいえ") << ", 衝突 "
                                    << robot.collisions().size() << " 件");
    if (code == 0 && (!robot.bunOnRack() || !robot.collisions().empty())) code = 1;
    return code;
  } catch (const std::exception& e) {
    G2_ERROR("エラー: " << e.what());
    return 2;
  }
}
