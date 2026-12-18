# Isaac Sim での実行 (Ubuntu 26.04 + Docker)

Isaac Sim 6.2 の対応 OS は Ubuntu 22.04 / 24.04 で、26.04 は対象外です。ROS 2 (Humble / Jazzy) も
26.04 には直接入りません。そこで **Isaac Sim も C++ アプリもコンテナで動かします**。
コマンドはすべてリポジトリの直下で実行します (設定は `compose.yaml`)。

```
ホスト (Ubuntu 26.04 + NVIDIA ドライバ + Docker)
 ├─ isaac コンテナ  nvcr.io/nvidia/isaac-sim:6.2.0 (中身は Ubuntu 24.04)
 │    シーンのランチャー。Isaac Sim 同梱の ROS 2 Jazzy ライブラリで通信
 └─ ros コンテナ    agibot-g2-ros:jazzy (ros:jazzy + 依存パッケージ)
      C++ アプリのビルドと実行、Isaac Sim 用 URDF の生成
  どちらもホストのネットワークを使い、ROS 2 (DDS) は UDP で通信 (docker/fastdds.xml)
```

## 必要なもの

- NVIDIA ドライバ (Isaac Sim 6.2 の動作確認は 595.58.03。公式コンテナの最低は 570.169)
- Docker Engine と Compose プラグイン
- NVIDIA Container Toolkit
- RTX 搭載 GPU (RTX 5070 Ti / RTX 6000 Ada を想定)

コンテナ内のスタンドアロンスクリプトはヘッドレスで動かします。画面で見たいときは
ライブストリーム (手順 4) を使います。

## 1. ホストの準備 (初回のみ)

NVIDIA Container Toolkit を入れたら、Docker に登録して GPU が見えるか確認します。

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
docker run --rm --gpus all ubuntu nvidia-smi
```

Isaac Sim 用のフォルダ (`~/docker/isaac-sim`) と `.env` を作ります。

```bash
docker/prepare_host.sh
```

NVIDIA Isaac Sim の EULA を確認し、同意する場合は `.env` に書き加えます。

```bash
echo "ACCEPT_EULA=Y" >> .env
```

画像 (1 枚 1 MB 前後) を UDP で通すため、ソケットのバッファ上限を上げておくと安定します。

```bash
sudo sysctl -w net.core.rmem_max=8388608
sudo sysctl -w net.core.wmem_max=8388608
```

再起動後も残すには、同じ 2 行 (`net.core.rmem_max=8388608` など) を `/etc/sysctl.d/90-g2-dds.conf` に書きます。

## 2. イメージを用意する

```bash
docker compose pull isaac
docker compose build ros
```

Isaac Sim のイメージは大きいので、初回の取得には時間がかかります。

## 3. ロボットモデルとアプリをビルドする

```bash
docker compose run --rm ros scripts/setup_g2_model.sh
docker compose run --rm ros cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DG2_WITH_ROS2=ON
docker compose run --rm ros cmake --build build -j
```

1 行目は AgibotTech/genie_sim_robot_model を固定コミットで取得し (約 230 MB)、
メッシュ付きの URDF を `build/g2_model/` に作ります。テストやモックもこのコンテナで動きます。

```bash
docker compose run --rm ros ctest --test-dir build --output-on-failure
docker compose run --rm ros ./build/g2_bread_to_toaster_mock
```

## 4. 動かす

端末 A でシーンを起動します (既定はヘッドレス)。

```bash
docker compose run --rm isaac
```

画面で見たい場合は、代わりにライブストリームで起動し、ホストの
**Isaac Sim WebRTC Streaming Client** から `127.0.0.1` に接続します。

```bash
docker compose run --rm isaac --livestream
```

初回は URDF から USD への変換とシェーダーの準備に時間がかかります
(USD は `~/docker/isaac-sim/g2_usd` に保存され、次回から再利用)。
ログに `[g2_scene] ready` が出たら、端末 B でアプリを起動します。

```bash
docker compose run --rm ros ./build/g2_bread_to_toaster_isaac
```

アプリは Isaac Sim の `/clock` に合わせて動きます。シーンを止めたら、アプリも起動し直してください。

ランチャーに引数を渡すと既定の `--headless` が置き換わるので、`--headless` か `--livestream` も一緒に指定します。

```bash
docker compose run --rm isaac --headless --bun-offset 0.05 0.0
```

| オプション | 内容 |
|---|---|
| `--headless` | 画面なし (既定) |
| `--livestream` | 画面なし + WebRTC ライブストリーム |
| `--bun-offset DX DY` | パンの位置をずらす [m] |
| `--physics-hz`, `--render-hz` | 物理と描画の周期 (既定 240 Hz / 60 Hz) |
| `--camera-skip N` | カメラ画像を (N+1) フレームに 1 回配信 (既定 5 → 10 Hz) |
| `--config PATH` | 設定ファイル (コンテナ内のパス。リポジトリは `/work`) |

## ROS 2 トピック

| トピック | 向き | 内容 |
|---|---|---|
| `/clock` | Isaac → アプリ | シミュレーション時刻 |
| `/g2_sim/joint_states` | Isaac → アプリ | 全関節の位置・速度 |
| `/g2_sim/joint_command` | アプリ → Isaac | position = 関節ドライブの目標、effort = 重力補償のフィードフォワード |
| `/g2_sim/joint_gains` | アプリ → Isaac | position = 剛性 [N·m/rad]、velocity = 減衰 [N·m·s/rad] |
| `/g2_sim/{head,hand_left}/{rgb,depth,camera_info}` | Isaac → アプリ | RGB (rgb8)、深度 (32FC1, m)、内部パラメータ |

「effort」は、実機のコントローラが内部で行う重力補償をシミュレータで再現するためのものです。
アプリが実機に対してトルクを送ることはありません。

## シーンの中身

- ロボット: 台座は固定。腰・頭・右腕・右グリッパは設定の初期姿勢で固く保持。
  左腕はアプリが接続してゲインを送るまで固く保持し、その後はアプリの剛性・減衰に切り替え。
- 左グリッパ: 主関節 `idx31_gripper_l_inner_joint1` を位置制御。従属関節 (URDF の mimic) は
  主関節の目標から計算してソフトウェアで追従させます。把持力の上限は `isaac.gripper_max_force`。
- パン: ドーム形のメッシュ (凸包の当たり判定)、質量 40 g、摩擦係数 `isaac.bun_friction`
- トースター: NT-D700 の外形・庫内寸法に合わせた箱の組み合わせ (庫内、焼き網、開いた扉)
- カメラ: 頭 (`head_link3`) と左手先 (`arm_l_end_link`) に、設定ファイルの取り付け姿勢と内部パラメータで配置。
  手先カメラの取り付け位置は推定値です。

## コンテナ構成の補足

- isaac コンテナは UID 1234 で動きます。リポジトリは `/work` に読み取り専用でつなぎ、
  書き込むのは `~/docker/isaac-sim` の下だけです。
- ros コンテナはホストのユーザーと同じ UID / GID で作るので、`build/` のファイルはホストのユーザーの持ち物になります。
- 2 つのコンテナはユーザーも IPC 名前空間も違うため、DDS の共有メモリ転送は使わず UDP だけにしています。
- `ROS_DOMAIN_ID` を変えるときは `.env` に `ROS_DOMAIN_ID=...` を書きます (両方のコンテナに効きます)。

## うまくいかないとき

- **EULA のエラーで isaac コンテナが止まる**: 手順 1 の `ACCEPT_EULA=Y` を確認してください。
- **`could not select device driver "nvidia"`**: NVIDIA Container Toolkit の登録 (手順 1) をやり直してください。
- **`~/docker/isaac-sim` への書き込みが拒否される**: `docker/prepare_host.sh` をもう一度実行してください。
- **アプリが「joint_states または /clock を受信できません」で止まる**: isaac コンテナで `[g2_scene] ready` が出ているか確認し、
  `docker compose run --rm ros ros2 topic list` で `/g2_sim/...` が見えるか確かめてください。
- **画像が届かない / 途切れる**: 手順 1 の sysctl を設定するか、`--camera-skip` を大きくしてください。
- **パンが滑る / 弾かれる**: 設定ファイルの `isaac.gripper_stiffness`、`gripper_max_force`、`bun_friction` を調整してください (未調整の目安値です)。

## 参考: Ubuntu 22.04 / 24.04 に直接入れる場合

Isaac Sim をワークステーション版で入れ、ROS 2 は 22.04 なら Humble、24.04 なら Jazzy を使います。
Isaac Sim (Python 3.12) を起動する端末では、システムの ROS 2 を source しないでください
(Isaac Sim が同梱の ROS 2 ライブラリを自動で選びます)。

ROS 2 を source した端末 (例: Jazzy):

```bash
source /opt/ros/jazzy/setup.bash
scripts/setup_g2_model.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DG2_WITH_ROS2=ON
cmake --build build -j
```

ROS 2 を source していない端末:

```bash
~/isaacsim/python.sh sim/isaac/run_g2_toaster_scene.py
```

ROS 2 を source した端末:

```bash
./build/g2_bread_to_toaster_isaac
```
