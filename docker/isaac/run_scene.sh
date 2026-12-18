#!/usr/bin/env bash
# Isaac Sim 公式コンテナの中で G2 のシーンを起動します (compose.yaml の isaac サービスから呼ばれます)。
# 引数はそのままランチャー (sim/isaac/run_g2_toaster_scene.py) に渡します。例: --headless / --livestream
set -euo pipefail

ISAAC_ROOT="${ISAAC_ROOT:-/isaac-sim}"
REPO="${G2_REPO:-/work}"
DISTRO="${G2_ISAAC_ROS_DISTRO:-jazzy}"

# Isaac Sim 同梱の ROS 2 ライブラリを使う (コンテナは Ubuntu 24.04 なので Jazzy)。
# 見つからない場合は ROS_DISTRO を未設定のままにして、Isaac Sim の自動選択に任せる。
ROS_LIB="${ISAAC_ROOT}/exts/isaacsim.ros2.core/${DISTRO}/lib"
if [ -d "${ROS_LIB}" ]; then
  export ROS_DISTRO="${DISTRO}"
  export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+${LD_LIBRARY_PATH}:}${ROS_LIB}"
else
  unset ROS_DISTRO
  echo "[run_scene] ${ROS_LIB} が見つからないため、ROS 2 ライブラリの選択を Isaac Sim に任せます" >&2
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

if [ ! -f "${REPO}/build/g2_model/g2_crs_omnipicker.urdf" ]; then
  echo "[run_scene] build/g2_model/g2_crs_omnipicker.urdf がありません。先に次を実行してください:" >&2
  echo "  docker compose run --rm ros scripts/setup_g2_model.sh" >&2
  exit 1
fi

cd "${ISAAC_ROOT}"
exec ./python.sh "${REPO}/sim/isaac/run_g2_toaster_scene.py" --usd-cache "${G2_USD_CACHE:-${ISAAC_ROOT}/g2_usd}" "$@"
