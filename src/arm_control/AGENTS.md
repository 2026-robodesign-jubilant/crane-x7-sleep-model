# CRANE-X7 インタラクション作業の指示

## 引き継ぐ文脈

作業開始時に、同じフォルダの `AGENT.md`、`HANDOFF_drowsiness.md`、`README.md` を読む。
詳細な検証手順が必要なときは `simulation/README.md` も読む。
日付付きの過去の記録よりも、現行コードと最新の追記を優先する。

- かいとさんの担当はインタラクション（内部状態管理・ジェスチャー認識）。目的はロボットに生命感を与えること。
- 合意済みの方針・目標の状態遷移・TODOは `AGENT.md` の「目標と合意事項」にある。
- 設計の軸は「状態 → パラメータ → 動作」。研究上の目標と実装済みの機能を区別する。
- 日本語で、操作の目的と仕組みを小さく説明し、一緒に理解しながら進める。
- 説明の依頼では、完成コードを一方的に渡して先へ進めない。
- 具体的な実装・修正・移行の依頼があるときは、その依頼を尊重して作業する。
- ユーザーが完了したと確認していない実機検証・GUI確認を、完了扱いにしない。
- `main` へ直接コミットせず、作業ブランチを使う。このリポジトリでは、作業ブランチを `main` へ統合して push してよい
  （2026-11-30 ユーザー指定。それまでは「指示があるときだけ」だった）。PR作成は、ユーザーが明示的に指示したときだけ行う。

## 現行の構成

- 通常起動の睡眠表現は `sleep_expression.py`。`drowsiness_expression.py` は旧表現と共通処理。
- `/joint_states` → 活動度 → 眠気 → 表現動作。表現の指令角速度（`/expression_joint_velocity`）を活動度から差し引く。
- 活動度は眠気の増加を遅くする。眠気ノードは `/wake` を外部刺激として眠気を下げ、`/sleep_state`
  （awake/drowsy/asleep）を配信する（2026-11-16）。表現ノードは `/sleep_state` で動く（drowsyでうとうと、asleepで呼吸。2026-12-07）。書類追従は未実装。
- このフォルダは ROS 2 パッケージ `arm_control`（ament_cmake。2026-12-18）。ノードは Python スクリプトのままで、
  ビルドで `lib/arm_control` に入ったものを launch（`launch/`）から起動する。スクリプトを足したら `CMakeLists.txt` に書く。
  `wave_wake_node.py` だけは venv の python で動かすので、`ros2 run` の対象にしていない（launch から起動する）。
- 通常の表現ノードはGazebo用の確認を行う。実機用は別の入口
  `hardware_sleep_expression.py` と `hardware_activity.launch.py` を使う。
  `HARDWARE_MOTION.md`を読む。2026-11-30 に実機（RealSense付き）で「待機→揺れ→静止→`/wake` で復帰」を確認し、
  同日午後に3回続けて再現した。その後 RealSense を外してウェブカメラを先端に付けることになった。
  2026-12-14 に、先端のウェブカメラ・ライト・固定具を大きめの箱（`TIP_BOXES`）として実機の衝突モデルに入れ、
  姿勢は、待機が肩10°・肘−115°・手首−60°、睡眠が肩0°・肘−105°・手首−60°、手先の回転は0°、先端は真下から15°前向き
  （RealSense とライトを結ぶ向きは先端の x。手先を90°回す案は板の突起が腕に当たり、真下向きは机に近すぎた）。
  同日、実機で「待機→うとうと→呼吸→RealSense の手振りで復帰」まで通った（15°前向きの版、`wave_webcam.launch.py drowsiness:=false` を併用）。
  うとうと中は手振りを数えない（かいとさんは数えたい意向。未着手）。軽く触れると全モーターとの通信が切れるコードがあり、未特定。
  同日、カメラは結局 RealSense に戻った（先端は RealSense＋ライト、板は `CRANE-X7_D435_Lightmount`）。2026-12-19 に、箱を板（STL）と RealSense（公式の取り付け位置）の
  実寸へ直した（RealSense が −x・ライトが +x。ライトは蝶番の範囲を全部覆う。グリッパーと指は箱にせず公式モデルで判定。板の前後は見積もりのまま）。実物との照合はまだ。手振りは RealSense のカラー画像を使う（`wave_webcam.launch.py device:=8`。実機と一緒に動かして起こせることを確認）。
- 手振り：`wave_detector.py`（切り返し回数）、`wave_wake_node.py`（MediaPipe、`.venv-mediapipe` で動かす）、
  `webcam_publisher.py`、`wave_webcam.launch.py`。深度の条件は使わない（2026-11-30）。
  RealSense は `wave_realsense.launch.py`（`realsense2_camera` のカラー画像。2026-12-18 追加、実物では未確認）。
- LED：`led_node.py` が `/sleep_state`・`/drowsiness` から `/led_brightness`（0〜1）を配信する（2026-12-07）。
  手動launchと実機launchで起動する。
  代わりに `simulation/led_viewer.py`（画面の丸いLED）で見る。Gazebo なしなら `launch/led_demo.launch.py`。
  STM32 へは `led_serial_node.py` がシリアルで送る（launch の `led_port:=`）。マイコン側は別の担当なので、このリポジトリでは作らない。
  形式は `LED_SERIAL.md`（マイコン担当とは未合意の案）。
- 本番デモは、実機で確認済みの版（タグ `demo-verified-1214`、`~/crane-x7-sleep-model-demo` に取り出し済み）をルートの `demo.sh` で起動する
  （手順は `DEMO.md`。2026-12-21）。デモ用に直したい変更は、実機で確認してからタグを付け直す。
- ユーザーから「動作指示は送らないで」と指定されている。
  エージェントは読み取り・ローカル修正/テストを行い、実機の起動/再起動や動作指令は送らない。

## 確認コマンド

以下はこのリポジトリのルートを作業ディレクトリとする。

数値・軌道データのテスト（画面は起動しない。`OK` が成功）:

```bash
source /opt/ros/jazzy/setup.bash
python3 src/arm_control/simulation/test_drowsiness.py
python3 src/arm_control/simulation/test_drowsiness_expression.py
python3 src/arm_control/simulation/test_sleep_expression.py
python3 src/arm_control/tests/test_led_node.py
python3 src/arm_control/tests/test_led_serial_node.py
```

`src/arm_control/tests/` の他のテストも同じように1ファイルずつ実行できる。
まとめて走らせるときは `colcon test --packages-select arm_control` のあと `colcon test-result --verbose`（2026-12-18 に登録）。

画面で動作を見る場合:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_control manual_activity.launch.py
```

Gazebo・RViz・グラフが起動し、静止状態から約30秒で眠気がしきい値に達する。
別端末で通信を見るときは ROS 環境を読み込み、`export ROS_DOMAIN_ID=87` を設定する。
`simulation/verify_*.py` は起動済みGazeboで関節を動かす検証であり、単体テストとは異なる。

必要な変更に応じて上記テストやビルドを実行する。資料だけの変更ではリンク・パス・記載の整合性を確認する。
実行していないGUI・実機検証を、今回確認したと報告しない。

## 記録の維持

実装や合意が変わったら `AGENT.md` と `HANDOFF_drowsiness.md` の関連箇所を更新する。
依存コードの変更は `THIRD_PARTY.md` に記録し、元のライセンスを保持する。
