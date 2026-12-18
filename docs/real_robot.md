# 実機 (GDK 4.2.5) での実行

> まだ実機では動かしていません。GDK バックエンドは公開ドキュメントの API をもとに書き、
> スタブでコンパイルだけ確認しています。最初は速度を落とし、非常停止を手元に置いて試してください。

## 前提

- G2 (左グリッパ: OmniPicker) に GDK 4.2.5 がインストールされていること (既定の場所: `~/.cache/agibot`)
- ビルドと実行は GDK が使えるマシンで行います (GDK ドキュメントの Deployment / Hybrid Deployment を参照)
- Pinocchio などの依存は README の「ビルドとテスト」と同じです
- トースター: **扉を開け、電源は切っておく**。位置を測って設定ファイルの `toaster.base_center` と `toaster.yaw`
  (ロボットの `base_link` 座標、底面中心) に書きます。ロボットの正面に近すぎると、差し込むときに
  左前腕が胴体に当たって計画が通りません。底面中心を前方 0.84 m 程度 (シミュレーションと同じ) か、
  それより少し左に置くのが目安です
- パン: テーブルの上で、頭カメラから見えて左腕が届く位置 (目安は `scene.bun_xy` の周辺)。
  左肩に近すぎる位置 (例: `scene.bun_xy` から手前に 10 cm・左に 10 cm) は、上腕が胴体に触れない計画が見つからず、
  腕を動かさずに止まります
- 右腕: アプリは右腕を開始時の位置に保持するだけです。トースターの上や左腕の通り道にかからない姿勢にしておいてください
- 左腕の開始姿勢: パンとトースターから離れ、頭カメラの視野をさえぎらない姿勢。最後はこの姿勢に戻ります。
  開始姿勢で腕が体に重なっている (自己干渉モデルで) と、腕を動かさずに止まります
- 動かす前に、往路から復路までの全動作を計画して自己干渉・環境干渉を確認します。
  安全な計画が見つからなければ、腕を動かさずに「計画」段階で止まります

## 1. ビルド

```bash
source /opt/ros/humble/setup.bash
source ~/.cache/agibot/app/env.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DG2_WITH_GDK=ON
cmake --build build -j
```

GDK を別の場所に置いている場合は、cmake に `-DGDK_HOME=/path/to/agibot` を加えるか、環境変数 `GDK_HOME` を設定します。
CMake は `${GDK_HOME}/app/gdk/build_dep/cpp/<アーキテクチャ>/` の `include/gdk/gdk.h` と `lib/libgdk_adapter.so` を探します。

## 2. 手先の深度カメラを有効にする (任意)

通常モードで出るのは頭のステレオ・頭カラー・頭深度・両手先カラーで、手先の深度は出ません。
手先深度を使うときは develop モードに切り替えます。

```bash
source ~/.cache/agibot/app/env.sh
gdk mode-switch --mode develop
```

元に戻すとき:

```bash
source ~/.cache/agibot/app/env.sh
gdk mode-switch --mode base
```

develop モードで個別のカメラを切り替える具体的な手順は 4.2.5 のドキュメントでは見つけられませんでした。
手先深度が届いているかは、GDK 付属の Web ビューアで確認できます。

```bash
cd ~/.cache/agibot/app/gdk/examples/python
source ~/.cache/agibot/app/env.sh
python3 camera_web_viewer.py
```

手先深度が取れない場合や `--no-wrist-camera` を付けた場合は、手先カメラでの補正を飛ばして頭カメラの結果で続行します。

## 3. 動かす前の確認

- Web ビューアで頭カラー・頭深度・左手先カラー (と左手先深度) が見える
- 非常停止ボタンが手元にあり、腕の届く範囲に人がいない
- トースターの扉が開いていて、電源が切れている
- 設定ファイルの速度 (`robot.max_joint_velocity` 0.6 rad/s、`task.linear_speed` 0.05 m/s) は最初はさらに下げてもよい

## 4. 実行

```bash
source ~/.cache/agibot/app/env.sh
./build/g2_bread_to_toaster_gdk
```

開始前に確認プロンプトが出ます (`--yes` で省略)。`--verbose` で詳しいログ、`--no-wrist-camera` で頭カメラだけを使います。

## アプリが使っている GDK の機能

| 用途 | API |
|---|---|
| 初期化・終了 | `GDKInit()` / `GDKRelease()` |
| 関節状態 | `Robot::GetJointStates` (位置は `motor_position` を使用)、`GetJointLimits` |
| 異常の監視 | `Robot::GetWholeBodyStatus` (非常停止、左腕・左グリッパのエラー) |
| 制御モードと剛性 | `SetControlMode(3)`、`SetJointImpedance(kp, 0)` (0 = 左腕) |
| 腕の指令 | `MoveArmJointServo(14 関節の位置, 周期 0.012 s, 0)` を 100 Hz で送信。右腕の 7 つは開始時の値のまま |
| グリッパ | `MoveEndEffectorJoint(位置, 速度, "left_tool")` (−0.785 で全開、0 で全閉) |
| 把持物の重さ | `SetPayload` (把持後に設定、離した後に 0 に戻す) |
| 画像 | `Camera({kHeadColor, kHeadDepth, kHandLeftColor, kHandLeftDepth})`、`GetLatestImage` / `GetNearestImage`、`GetCameraIntrinsic` |
| カメラの取り付け姿勢 | `TF::GetTfFromSensor` (`kHeadRGBDToHeadLink3`、`kLeftHandRGBDToArmLEndLink`、深度→カラー) |

関節剛性は GDK の範囲 (関節 1〜3: 50〜500、関節 4: 60〜600、関節 5〜7: 30〜300) に収めて送ります。
設定の既定値は `[300, 300, 300, 360, 150, 150, 150]` です。

## 実機で確かめること

1. **カメラの取り付け姿勢**: TF から取れなかった場合は警告を出して設定ファイルの値を使います。
   頭カメラで検出したパンの位置が実際とずれていないか、最初は把持の手前で止めて確認してください。
2. **手先カメラの歪み**: 手先カラーは魚眼です。`GetCameraIntrinsic` の歪み係数を OpenCV の
   k1, k2, p1, p2, k3… として扱っています。魚眼モデル (等距離射影など) だった場合は `src/perception/camera.cpp` の変換を変える必要があります。
3. **画像バッファの並び**: `Image::data_view` の型と並びはドキュメントに記載がないため、
   `src/robot/gdk_robot.cpp` でいくつかの形に対応させています。画像が崩れる場合はここを確認してください。
4. **グリッパの開き幅**: `gripper.opening_table` は URDF から計算した「位置 ↔ 指の間隔」です。
   いくつかの位置で実測して表を合わせてください (把持判定に使います)。
5. **トースターの位置**: 設定ファイルの値をそのまま使います。数 mm の誤差で庫内の縁に当たる可能性があります。
6. **外力の判定**: 想定外の接触は、関節トルク (effort) から重力分を引いた値が 6 N·m を超えたときに検出します
   (`task.contact_torque_threshold`)。実機の effort のノイズに合わせて調整してください。
