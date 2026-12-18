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

### 別の PC のブラウザで見る

ROS イメージには `web_video_server` を含めています。ブラウザで見る場合は、
端末 A の `docker compose run --rm isaac` の代わりに次を実行すると、
シーンと映像サーバーをバックグラウンドで維持できます。手動起動したシーンは先に停止してください。

```bash
docker compose --profile viewer up -d isaac viewer
docker compose logs -f isaac
```

`[g2_scene] ready` を確認したら、上記と同じ C++ アプリのコマンドを別端末で実行します。

閲覧するローカル PC で SSH トンネルを作ります (`ubuntu@HOST` は普段の SSH 接続先に置き換えます)。

```bash
ssh -N -L 8080:127.0.0.1:8080 ubuntu@HOST
```

ローカル PC のブラウザで次を開くと、ロボット・パン・トースターを含む全景を表示します。
頭カメラや手先カメラは `http://localhost:8080/` の一覧から選べます。

```text
http://localhost:8080/stream_viewer?topic=/g2_sim/overview/rgb
```

HTTP サーバーはシミュレーション PC の `127.0.0.1` だけで待ち受けます。
認証のない映像サーバーを LAN やインターネットに直接公開せず、SSH 経由で閲覧してください。
WebRTC クライアントのインストールやファイアウォールのポート開放は不要です。
停止するには `docker compose --profile viewer stop isaac viewer` を実行します。
パンを初期位置に戻して再実行するには `docker compose restart isaac` を実行し、
再び `[g2_scene] ready` を待ってから C++ アプリを起動してください。

### 全景を MP4 に録画する

録画スクリプトは Isaac Sim の全景 ROS 画像を直接受信して FFmpeg で保存します
(ブラウザ録画ではありません)。シミュレーション時刻に合わせて固定フレームレートへ変換します。
既定の 10 fps は描画 60 Hz・`camera_frame_skip: 5` に対応します。設定を変えた場合は
`--fps` も変更してください。FFmpeg がない場合は `docker compose build ros` でイメージを更新します。

まず `docker compose restart isaac` で初期状態に戻し、`[g2_scene] ready` を待ちます。
端末 A で録画を開始します (出力と停止ファイルには、まだ存在しない名前を指定します)。

```bash
docker compose run --interactive=false --rm ros python3 scripts/record_overview.py \
  /work/build/g2-bread.mp4 --stop-file /work/build/g2-bread.stop
```

`first frame` が表示されたら、端末 B でタスクを実行します。
完了後、復帰姿勢を録画してから停止ファイルを作ると MP4 が確定します。

```bash
docker compose run --rm ros ./build/g2_bread_to_toaster_isaac
sleep 10
touch build/g2-bread.stop
```

端末 A の `ffmpeg=0` と終了を確認してください。再録画時は異なるファイル名を使用します。
別の PC に取り込む場合は SSH 接続先を置き換えて、例えば次を実行します。

```bash
scp ubuntu@HOST:/home/ubuntu/agibot_g2_control/build/g2-bread.mp4 .
```

ランチャーに引数を渡すと既定の `--headless` が置き換わるので、`--headless` か `--livestream` も一緒に指定します。

```bash
docker compose run --rm isaac --headless --bun-offset 0.05 0.0
```

| オプション | 内容 |
|---|---|
| `--headless` | 画面なし (既定) |
| `--livestream` | 画面なし + WebRTC ライブストリーム |
| `--bun-offset DX DY` | パンの位置をずらす [m] |
| `--physics-hz`, `--render-hz` | 物理と描画の周期 (設定ファイルでは 1000 Hz / 60 Hz) |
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
| `/g2_sim/overview/rgb` | Isaac → 映像サーバー | 全景カメラの RGB (rgb8) |

「effort」は、実機のコントローラが内部で行う重力補償をシミュレータで再現するためのものです。
アプリが実機に対してトルクを送ることはありません。

## シーンの中身

- ロボット: 台座は固定。腰・頭・右腕は設定の初期姿勢で固く保持。
  左腕はアプリが接続してゲインを送るまで固く保持し、その後はアプリの剛性・減衰に切り替え。
- 初期姿勢: 両肘を約90度曲げ、左右の手先をそれぞれ前方に向けます。
  トースターとの接触を避けるため上腕を少し外側へ開き、両腕を交差させません。
- 左グリッパ: 主関節 `idx31_gripper_l_inner_joint1` を位置制御。従属関節 (URDF の mimic) は
  主関節の目標から計算してソフトウェアで追従させます。把持力の上限は `isaac.gripper_max_force`。
  軽い指リンクの安定した接触のため、物理周期は 1000 Hz、剛性は 5 N·m/rad、
  減衰は 0.05 N·m·s/rad、トルク上限は 0.5 N·m としています。
- 右グリッパ: 左と同じ指用ゲインで初期姿勢を保持し、従属関節に過大な腕用ゲインを設定しません。
- URDF 変換: `physx` variant を選択し、慣性のない固定フレームリンクには
  シミュレーション用の質量 0.1 kg / 対角慣性 1e-4 kg·m² を補います。
  起動後は URDF の関節速度上限を物理エンジンにも設定します。
- 自己干渉:
  IK は左腕のみを指令しますが、C++ モデルは右腕も movable joint として保持し、モック・Isaac・GDK の
  状態配信から実測値を取り込みます。必要なモデル関節が欠落または非有限なら、neutral 値で代用せず初期化/
  状態更新を失敗させます。モックと Isaac の初期値は `scene.initial_joints` から設定し、Isaac の右腕は
  その姿勢で保持します。
  C++ の経路チェッカーとモックは、胴体・頭・多くの腕リンク・グリッパ周辺をリンク原点の球で近似します。
  これらは実形状を常に包含するとは限らず、偽陰性・偽陽性のどちらもあり得ます。
  胴体 `body_link5` と左前腕 `arm_l_link5` の組は、球判定の代わりに既存の大きな包含箱同士で検査します。
  collision 形状だけの小さい箱へ縮小すると可視外装を見落とすため、包含箱は縮小していません。
  ローカル座標の範囲は胴体 `x=[-0.201,0.148], y=[-0.166,0.166], z=[-0.016,0.567] m`、
  前腕 `x=[-0.056,0.054], y=[-0.081,0.081], z=[0.102,0.342] m` です。
  SAT の分離距離はこの AABB 包含形状に対する値であり、実 collision メッシュ間の最短距離ではありません。
  そのため、collision 形状が離れていても AABB が重なる偽陽性は残ります。可視メッシュ・実機外装は
  collision 形状と異なり、実機外装の包含・形状誤差は未検証です。実際、生成 URDF の胴体可視形状は
  z が約 0.566 m まで伸びますが、collision メッシュは約 0.465 m までです。
  ある固定関節姿勢で独立に測定した collision メッシュ対前腕 collision 粗球の距離は約 -9.1 mm
  (交差)、初期関節姿勢では約 +233 mm でした。これは姿勢間の経路や他リンクの無接触を証明しません。
  測定は `scripts/check_torso_forearm_clearance.py` が生成 URDF の STL 三角形と 5 個の collision 球に対して
  点-三角形距離を計算し、同じ姿勢の AABB-SAT 値も並べて示します。前回「側方姿勢で約 40 mm」とした関節値は
  保存されていないため、その数値は再現・確認できていません。
  前腕の区間検査は AABB の分離を中点からの関節移動上限で細分化しますが、他の自己干渉ペアは
  離散サンプル検査です。追従誤差、実機形状誤差、サンプル外の他リンク衝突は未保証です。
  Isaac Sim の PhysX 自己衝突は、現状では OmniPicker mimic/loop 機構を含む物理発散の既往があるため無効です。
  これは無接触の証拠ではなく、C++ 判定は PhysX の接触・反力検証の代用ではありません。
  collision メッシュ、URDF、Isaac の自己衝突を変更するときは別途安定性試験が必要です。
  他の部位は未検証のため、全体の無接触の保証には使えません。
  軌道開始時の自己干渉も含め、指令軌道の全サンプルを検査します。
  胴体・左前腕の箱に限り、固定した他関節とサンプル間の関節線形補間を前提に
  区間を保守的に検査し、検証できない場合も拒否します。
  他ペアのサンプル間や、実測軌道の無接触は保証されません。
  現在の既定経路はトースター前姿勢の IK 候補を生成できず、把持前の計画段階で停止します。
  このため、無干渉経路と独立した接触検証が確立するまで実機で実行しないでください。
  現在の Genie/OmniPicker URDF のミミック・ループ機構を PhysX 全自己衝突モードで有効化すると
  関節状態が非有限になったため、Isaac 側のアーティキュレーション自己衝突は無効です。
  これは安全な代替ではなく、Isaac の自己接触も未検証です。
  変換設定を変更した場合は USD キャッシュのバージョンが更新され、古いキャッシュを再利用しません。
- パン: ドーム形のメッシュ (凸包の当たり判定)、質量 40 g、摩擦係数 `isaac.bun_friction`
- 床: 固定台座の原点より下へ配置し、URDF の車輪 (下端 z=-0.04 m) が床に埋まらないようにします。
- 全景カメラ: `/g2_sim/overview/rgb`。G2 全体とパンを映す固定カメラです。
  パンの初期位置側に寄せた、トースターの開口部を見通せる低い斜めの角度で撮影します。
- トースター: NT-D700 の外形・庫内寸法に合わせた箱の組み合わせ (庫内、焼き網、開いた扉)
- カメラ: 頭 (`head_link3`) と左手先 (`arm_l_end_link`) に、設定ファイルの取り付け姿勢と内部パラメータで配置。
  手先カメラの取り付け位置は推定値です。

### 2026-12-18 の許可済みコンテナ検証

すべての Docker 操作を `sg docker -c '...'` で実行し、ROS ドメインは **173** に隔離しました。
既存差分は保持し、閾値・自己衝突有効設定は緩めていません。

- `cmake --build build -j2` は成功。`ctest --test-dir build --output-on-failure` は **12実行単位中11成功**。
  `test_task_mock` 内は12ケース中9成功、従来の成功期待3ケース
  (`PutsTheBunIntoTheToaster`, `HandlesDifferentBunPositions`, `WorksWithoutWristCamera`) は計画段階で失敗します。
  胴体・前腕検出、サンプル間拒否、近接した妥当な短区間、包含箱の保守的拒否、
  右腕状態の欠落/非有限値の回帰ケースは成功しました。
- 独立形状ツールの点–三角形距離、回転箱SAT、内部包含の Python 回帰3ケースは成功。
  初期の左腕関節 `[1.101730,-1.35,-1.570796,-1.570796,0,0.12,0]` で
  collision メッシュ対粗球は **233.05 mm**、計画包含箱SATは **82.77 mm**。
  交差候補 `[1.94559624,-1.51755858,-0.9799624,-1.68764468,1.5343384,0.63489598,0.61437848]` は
  collision形状が **-9.10 mm**、包含箱SAT **-98.80 mm**。
  別の単一候補 `[1.08064772,-1.55341040,-0.74773090,-1.63464943,-0.45734524,-0.37733983,-0.20317123]` は
  collision形状 **84.92 mm** に対し包含箱SAT **-8.38 mm**。可視形状の無干渉は未検証で、箱の拒否は維持しています。
  胴体collisionの三角形頂点810個中571個は原点半径0.120 m球の外側
  (最大353.08 mmの突出)で、原点球が包含近似でないことも再確認しました。
  前腕DAEのidentity nodeの生頂点29928個はすべて原点半径0.070 m球の外側です。
  URDF粗球5個の和集合からも1528個が外側 (最大6.83 mm)でした。ただしDAEの `Y_UP` メタデータと
  各importerの座標変換の一致は未検証で、この頂点比較をIsaac実形状や実機接触の証拠とはしません。
- Isaacは46 DOFで起動し、`/g2_sim/joint_states` の単一publisherと有限の位置/速度を直接購読で確認しました。
  publisherのROSノード名は `_NODE_NAME_UNKNOWN_` でしたが、隔離ドメイン内の起動したIsaacとグラフ定義、
  単一endpoint GIDを対応させています。初期の実測左腕
  `[1.1025,-1.3502,-1.5707,-1.5703,0,0.1201,0]` で独立collision距離は **232.98 mm**。
  右腕実測は `[-1.1024,-1.3502,1.5707,-1.5703,0,0.1201,0]` で計画モデルに取り込まれます。
  腰の `idx03_body_joint3=0.3527` は指令初期値 `0.349066` からずれるため、固定値代用はしません。
  左グリッパ実測は `-0.7854`、計画モデルの縮約指関節は既定0のままです。指形状/動力学の一致は未検証です。
- Isaacタスクは頭カメラでパンを検出した後、把持・載置計画段階で停止しました。
  yaw候補 `0.32409,0.62409,0.0240895,0.9,-0.27591 rad` と各80 IK seedの探索では、
  把持経由/トースター前姿勢を認証できません。最後の拒否は胴体–左手首球の **-13.77 mm**。
  これは球近似の距離で、実形状の接触証拠ではありません。有限探索から経路不存在とは結論しません。
  把持前移動、アプローチ、把持、持ち上げ、トースター前移動、載置、退避、復帰は**未到達・未検証**。
  物理把持成功も無接触経路も確認していません。停止後も関節位置/速度は有限でした。
- 実行ログは `build/g2-clearance-{tests,mock,isaac,isaac-task,joint-source,post-state}.log`。
  検証用ROSコンテナは終了時に削除され、起動したIsaacコンテナだけを停止しました。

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
- **起動直後に関節が NaN になる**: 床と車輪の初期貫通を確認してください。
  ランチャーは非有限の関節位置・速度を検出すると停止します。エラーログを放置して再生し続けないでください。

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
