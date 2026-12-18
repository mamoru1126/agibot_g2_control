# サードパーティ

## AgiBot G2 ロボットモデル (genie_sim_robot_model)

- 対象: `third_party/g2_description/urdf/g2_crs_omnipicker.urdf`
- 取得元: https://github.com/AgibotTech/genie_sim_robot_model
  - `robots/genie/g2/g2_crs_omnipicker.urdf.xacro` を xacro で展開したもの
  - コミット `fb6de335f6a293605204a17608cf0b22b1fef6de`
- ライセンス: Apache License 2.0 (全文は `third_party/g2_description/LICENSE`)
- Copyright: AgiBot
- このリポジトリでの変更点:
  - `visual` / `collision` / `collision_checking` / `loop_joint` 要素を削除 (運動学・動力学モデルとしてのみ使用)
  - リンク・関節・慣性パラメータ・関節リミットは変更していません
  - TCP フレーム (`gripper_l_center_link`) はファイルには含めず、アプリが読み込み時に追加します

Isaac Sim 用のメッシュ付き URDF は `scripts/setup_g2_model.sh` が同じコミットから
`build/g2_model/` に生成します (リポジトリには含めません)。

## AgiBot GDK

GDK 4.2.5 のヘッダとライブラリはリポジトリに含めていません。実機ビルド時は `GDK_HOME`
(既定 `~/.cache/agibot`) から参照します。`tests/gdk_stub/` は公開ドキュメントの API 一覧をもとに
コンパイル確認用に作ったスタブで、GDK のコードは含みません。
