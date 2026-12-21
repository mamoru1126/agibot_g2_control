# agibot_g2_control

AgiBot G2 の**左腕だけ**を動かして、テーブルの上の丸パンをつかみ、オーブントースター
(Panasonic NT-D700-K) の焼き網に載せて、最初の姿勢に戻る C++ プログラムです。
同じコードを、モック (物理なしの簡易シミュレータ)、Isaac Sim、実機 (GDK 4.2.5) で動かせます。

仕組みの解説 (Isaac Sim と実機のインターフェースの対応を含む) は
[GitHub Pages の資料](https://mamoru1126.github.io/agibot_g2_control/) にまとめています
(ソースはリポジトリ直下の `index.html`)。

## 動作の流れ

1. 頭の RGB-D カメラでパンを見つけ、ドーム形状をあてはめて位置と大きさを求める
2. 手先を近づけ、左手先の RGB-D カメラで測り直して補正する (頭カメラとの差が 5 cm 以内なら採用)
3. Pinocchio で IK を解き、干渉チェック済みの関節軌道で把持位置へ動かす
4. OmniPicker を閉じてつかむ (閉じたあとの開き幅で把持を確認し、ペイロードを設定)
5. 持ち上げ → トースターの手前 → 庫内へ水平に差し込み → 焼き網の上で離す
6. 後退し、往路を逆にたどって開始時の姿勢へ戻る

## 制御の考え方: トルクは送らない

GDK 4.2.5 にはトルクを直接指令する API がありません。そこでアプリは関節インピーダンスモード
(`SetControlMode(3)`、剛性は `SetJointImpedance`) にして、100 Hz で関節目標
(`MoveArmJointServo`) を送るだけにしています。重力補償はロボット側のコントローラが行います。
GDK の資料のどこから判断したか、重力補償をどう分担しているかは、
[資料ページの「トルクを送らない理由と重力補償」](https://mamoru1126.github.io/agibot_g2_control/#torque) にまとめています。

シミュレータも実機に合わせています。アプリからは同じインタフェースでしか動かせず、
シミュレータ側の `SimulatedG2Controller` が G2 のコントローラ役として
「関節 PD (剛性 = 指令した kp) + Pinocchio で計算した重力 g(q) のフィードフォワード」を作ります。

アプリ側での Pinocchio の用途は、FK / IK / ヤコビアン、外力トルクの推定 (effort − g(q))、
ペイロードのモデル化、干渉チェックです。

## ディレクトリ構成

| パス | 内容 |
|---|---|
| `include/g2/core`, `src/core` | 設定、ロボットモデル (Pinocchio)、IK、軌道生成、安全監視、グリッパ換算 |
| `include/g2/perception`, `src/perception` | カメラモデル、平面あてはめ、パン検出、把持・配置の計画 |
| `include/g2/robot`, `src/robot` | ロボット共通インタフェースと各バックエンド (モック / Isaac Sim / GDK)、G2 コントローラの模擬、シーン |
| `include/g2/task`, `src/task` | タスク本体 (段階ごとの処理)、干渉チェック、サーボ実行 |
| `apps/` | 実行ファイル: `main_mock.cpp` / `main_isaac.cpp` / `main_gdk.cpp` |
| `tests/` | GoogleTest によるテスト 13 本、GDK のコンパイル確認用スタブ |
| `config/g2_bread_to_toaster.yaml` | すべての設定 (カメラ、トースター位置、把持パラメータ、シーン) |
| `sim/isaac/run_g2_toaster_scene.py` | Isaac Sim 6.2 のシーン (ロボット、テーブル、パン、トースター、カメラ、ROS 2) |
| `scripts/setup_g2_model.sh` | Isaac Sim 用のメッシュ付き URDF を生成 |
| `compose.yaml`, `docker/` | Docker 構成 (Isaac Sim 公式コンテナ + ROS 2 Jazzy のビルド・実行用コンテナ) |
| `third_party/g2_description` | G2 の URDF (運動学・動力学のみ、Apache-2.0) |
| `docs/` | 計画書、Isaac Sim と実機の手順 |

## ビルドとテスト

**Ubuntu 26.04 など、ROS 2 を直接入れられないホスト**では Docker を使います
(初回の準備は [docs/isaac_sim.md](docs/isaac_sim.md) の手順 1〜2)。

```bash
docker compose build ros
docker compose run --rm ros cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
docker compose run --rm ros cmake --build build -j
docker compose run --rm ros ctest --test-dir build --output-on-failure
```

**Ubuntu 22.04 (ROS 2 Humble) / 24.04 (Jazzy)** なら直接ビルドできます。下は Jazzy の例です (Humble は `jazzy` を `humble` に)。

```bash
sudo apt install ros-jazzy-pinocchio libopencv-dev libyaml-cpp-dev libgtest-dev libeigen3-dev cmake g++
source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

CMake のオプション:

| オプション | 既定 | 内容 |
|---|---|---|
| `G2_WITH_ROS2` | `AUTO` | Isaac Sim 用バックエンド (`g2_bread_to_toaster_isaac`)。rclcpp が見つかればビルド |
| `G2_WITH_GDK` | `AUTO` | 実機用バックエンド (`g2_bread_to_toaster_gdk`)。`GDK_HOME` に GDK があればビルド |
| `GDK_HOME` | `~/.cache/agibot` | GDK のインストール先 (環境変数でも指定可) |
| `G2_GDK_STUB` | `OFF` | CI 用。GDK なしで実機バックエンドをコンパイル確認する (実機では使わない) |
| `G2_BUILD_TESTS` | `ON` | テストのビルド |

GDK のヘッダとライブラリはこのリポジトリに含めていません。

## 実行

モック (物理エンジンなし。カメラ画像はレイキャストで生成)。Docker の場合は先頭に `docker compose run --rm ros` を付けます。

```bash
./build/g2_bread_to_toaster_mock
./build/g2_bread_to_toaster_mock --bun-offset 0.05 0.05
```

`--bun-offset DX DY` でパンの位置を設定ファイルの値からずらせます。共通オプション:
`--config PATH`、`--verbose`、`--no-wrist-camera` (手先カメラでの補正をしない)。

- Isaac Sim (Ubuntu 26.04 + Docker): [docs/isaac_sim.md](docs/isaac_sim.md)
- 実機: [docs/real_robot.md](docs/real_robot.md)
- 設計と計画: [docs/plan.md](docs/plan.md)

## 現在の状況

- 確認済み: ビルド、テスト 13 本 (C++) と Python のテスト、モックでの一連の動作 (パンの位置を変えた
  13 通りのうち 12 通りで成功し、自己干渉・環境干渉なし。左肩に近すぎる 1 通りは、腕を動かさずに計画段階で止まる)。
  動かす前に、往路から復路までの全動作を計画して干渉を確認します
- 自己干渉: URDF の衝突形状 (腕の球、胴体・頭・右グリッパの凸包) で判定します。経緯は
  [log/2026-12-18-g2-self-collision.md](log/2026-12-18-g2-self-collision.md)
- Isaac Sim: 自己衝突なしでのタスク成功を 1 回確認済み (2026-12-18)。PhysX の自己衝突ありは段階確認
  (静止、グリッパー開閉、腕の移動、胴体への押し込み) に合格 (2026-12-21)。自己衝突ありのタスク全体は未確認
  (手順は [docs/isaac_sim.md](docs/isaac_sim.md) の 5.)
- 未確認: 実機 (GDK はスタブでコンパイル確認のみ)
- 実機で合わせ込みが必要なもの: トースターの位置 (ロボットに近すぎると計画が通りません)、
  手先カメラ (魚眼) の歪みモデル、GDK の画像バッファ (`DataView`) の並び、グリッパの開度換算

## ライセンス

`third_party/` のファイルは各ライセンスに従います ([third_party/NOTICE.md](third_party/NOTICE.md))。
