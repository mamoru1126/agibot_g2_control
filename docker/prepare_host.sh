#!/usr/bin/env bash
# Docker で動かす前のホスト側の準備 (初回のみ)。リポジトリの直下で実行します。
#   1. Isaac Sim コンテナ用のキャッシュ・ログ・設定フォルダを ~/docker/isaac-sim に作り、
#      コンテナのユーザー (UID 1234) に渡す (sudo が必要)
#   2. .env に HOST_UID / HOST_GID を書く (ros コンテナが作るファイルの所有者をホストのユーザーに揃える)
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA_DIR="${HOME}/docker/isaac-sim"

for d in cache/main cache/computecache cache/kit logs config data pkg hub g2_usd; do
  mkdir -p "${DATA_DIR}/${d}"
done
sudo chown -R 1234:1234 "${DATA_DIR}"
echo "作成しました: ${DATA_DIR}"

ENV_FILE="${REPO_ROOT}/.env"
touch "${ENV_FILE}"
grep -q '^HOST_UID=' "${ENV_FILE}" || echo "HOST_UID=$(id -u)" >> "${ENV_FILE}"
grep -q '^HOST_GID=' "${ENV_FILE}" || echo "HOST_GID=$(id -g)" >> "${ENV_FILE}"
echo "書き込みました: ${ENV_FILE}"
if ! grep -q '^ACCEPT_EULA=Y' "${ENV_FILE}"; then
  echo "Isaac Sim コンテナを使うには、NVIDIA Isaac Sim の EULA を確認したうえで .env に ACCEPT_EULA=Y を追加してください"
fi
