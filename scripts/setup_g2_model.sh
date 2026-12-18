#!/usr/bin/env bash
# Isaac Sim 用に、メッシュ付きの G2 URDF (腕: crs、グリッパ: OmniPicker) を生成します。
#
#   AgibotTech/genie_sim_robot_model (Apache-2.0) を固定コミットで取得し、xacro で URDF を作り、
#   package:// のメッシュパスを絶対パスに書き換えます。出力先: build/g2_model/g2_crs_omnipicker.urdf
#
# 使い方 (リポジトリの直下で):
#   docker compose run --rm ros scripts/setup_g2_model.sh   # Docker (Ubuntu 26.04 など)
#   scripts/setup_g2_model.sh                                # ROS 2 (Humble / Jazzy) を source した端末
# 出力先を変える場合は第 1 引数にディレクトリを指定します。
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="$(mkdir -p "${1:-${REPO_ROOT}/build/g2_model}" && cd "${1:-${REPO_ROOT}/build/g2_model}" && pwd)"
COMMIT="fb6de335f6a293605204a17608cf0b22b1fef6de"
URL="https://github.com/AgibotTech/genie_sim_robot_model.git"
PKG="genie_sim_robot_model"
SRC="${OUT_DIR}/${PKG}"
PREFIX="${OUT_DIR}/ament_prefix"
XACRO_FILE="${SRC}/robots/genie/g2/g2_crs_omnipicker.urdf.xacro"
OUT_URDF="${OUT_DIR}/g2_crs_omnipicker.urdf"

if ! command -v xacro >/dev/null 2>&1; then
  echo "xacro が見つかりません。ROS 2 を source するか、docker compose run --rm ros で実行してください" >&2
  exit 1
fi

# 1. ロボットモデルを固定コミットで取得 (浅い取得。2 回目以降はスキップ)
if [ ! -d "${SRC}/.git" ]; then
  git init -q "${SRC}"
  git -C "${SRC}" remote add origin "${URL}"
fi
if [ "$(git -C "${SRC}" rev-parse -q --verify HEAD 2>/dev/null || true)" != "${COMMIT}" ]; then
  echo "${PKG} (${COMMIT}) を取得しています..."
  git -C "${SRC}" fetch -q --depth 1 origin "${COMMIT}"
  git -C "${SRC}" checkout -q --detach FETCH_HEAD
fi

# 2. xacro の $(find genie_sim_robot_model) を解決できるよう、仮の ament プレフィックスを作る
mkdir -p "${PREFIX}/share/ament_index/resource_index/packages"
touch "${PREFIX}/share/ament_index/resource_index/packages/${PKG}"
ln -sfn "${SRC}" "${PREFIX}/share/${PKG}"

# 3. xacro で URDF を生成し、メッシュを絶対パスにする
AMENT_PREFIX_PATH="${PREFIX}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}" xacro "${XACRO_FILE}" -o "${OUT_URDF}"
sed -i "s#package://${PKG}/#${SRC}/#g" "${OUT_URDF}"

if grep -q "package://" "${OUT_URDF}"; then
  echo "警告: 未解決の package:// が残っています: ${OUT_URDF}" >&2
fi
echo "生成しました: ${OUT_URDF}"
