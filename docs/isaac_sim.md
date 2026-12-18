# Isaac Sim での実行

Isaac Sim 6.2 のシーン (G2、テーブル、丸パン、扉の開いたトースター、頭と左手先の RGB-D カメラ) を
Python ランチャーで起動し、C++ アプリが ROS 2 経由で動かします。

## 必要なもの

- Ubuntu 22.04 と ROS 2 Humble (`ros-humble-ros-base`, `ros-humble-xacro`)
- Isaac Sim 6.2 (以下では `~/isaacsim` に置いた例で書いています)
- RTX 搭載 GPU (RTX 5070 Ti / RTX 6000 Ada を想定)

Isaac Sim 6.2 は Python 3.12 で動き、Humble 用の ROS 2 ライブラリを同梱しています。
システムの Humble は Python 3.10 なので、**Isaac Sim を起動する端末では `/opt/ros/humble/setup.bash` を source しません**。
C++ アプリは別の端末でシステムの Humble を使います。

## 1. ロボットモデルを用意する (初回のみ)

ROS 2 を source した端末で実行します。`build/g2_model/g2_crs_omnipicker.urdf` (メッシュ付き) ができます。

```bash
source /opt/ros/humble/setup.bash
scripts/setup_g2_model.sh
```

AgibotTech/genie_sim_robot_model を固定コミットで取得し (ディスク使用量 約 230 MB)、xacro で展開します。

## 2. C++ アプリをビルドする

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DG2_WITH_ROS2=ON
cmake --build build -j
```

## 3. シーンを起動する (端末 A)

ROS 2 を source していない新しい端末で、リポジトリの直下から実行します。

```bash
~/isaacsim/python.sh sim/isaac/run_g2_toaster_scene.py
```

初回は URDF から USD への変換に時間がかかります (結果は `build/g2_usd/` に保存され、次回から再利用)。
ログに `[g2_scene] ready` が出たら準備完了です。

| オプション | 内容 |
|---|---|
| `--config PATH` | 設定ファイル (既定: `config/g2_bread_to_toaster.yaml`) |
| `--headless` | 画面を出さない |
| `--bun-offset DX DY` | パンの位置をずらす [m] |
| `--physics-hz`, `--render-hz` | 物理と描画の周期 (既定 240 Hz / 60 Hz) |
| `--urdf PATH`, `--robot-usd PATH` | 別の URDF、または変換済み USD を使う |

## 4. アプリを起動する (端末 B)

```bash
source /opt/ros/humble/setup.bash
./build/g2_bread_to_toaster_isaac
```

アプリは Isaac Sim の `/clock` に合わせて動きます。Isaac Sim の再生を止めたら、アプリも起動し直してください。
両方の端末で `ROS_DOMAIN_ID` を同じ値にしてください (未設定なら両方 0)。

## ROS 2 トピック

| トピック | 向き | 内容 |
|---|---|---|
| `/clock` | Isaac → アプリ | シミュレーション時刻 |
| `/g2_sim/joint_states` | Isaac → アプリ | 全関節の位置・速度 |
| `/g2_sim/joint_command` | アプリ → Isaac | position = 関節ドライブの目標、effort = 重力補償のフィードフォワード |
| `/g2_sim/joint_gains` | アプリ → Isaac | position = 剛性 [N·m/rad]、velocity = 減衰 [N·m·s/rad] |
| `/g2_sim/{head,hand_left}/{rgb,depth,camera_info}` | Isaac → アプリ | RGB (rgb8)、深度 (32FC1, m)、内部パラメータ |

関節トルクの「effort」は、実機のコントローラが内部で行う重力補償をシミュレータで再現するためのものです。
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

## うまくいかないとき

- **アプリが「joint_states または /clock を受信できません」で止まる**: ランチャーが再生中か、
  `ROS_DOMAIN_ID` が揃っているかを確認してください。端末 A で ROS 2 を source していると、
  ブリッジが読み込めないことがあります。
- **`URDF not found`**: 手順 1 を実行してください。
- **パンが滑る / 弾かれる**: 設定ファイルの `isaac.gripper_stiffness`、`gripper_max_force`、`bun_friction` を調整してください (未調整の目安値です)。
- **OmniGraph のノードが見つからないというエラー**: Isaac Sim のバージョンでノード名が変わることがあります。
  6.2 以外で動かす場合はランチャーの `build_graph()` のノード名を確認してください。
