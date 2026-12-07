# CRANE-X7 の活動度・眠気・睡眠表現

関節の活動度から眠気を更新し、CRANE-X7 が下を向いてゆっくり揺れる ROS 2 シミュレーションです。
旧ワークスペースからチームリポジトリを経て、このリポジトリへ移しました（2026-11-16）。
自作ノードは Python スクリプトとして起動します。このフォルダ自体はまだ ament パッケージではありません。

## セットアップ

Ubuntu 24.04 / ROS 2 Jazzy と Gazebo、MoveIt 2 を使用します。
以下はこのリポジトリのルートで実行してください。
`crane_x7_description` は同梱していないので、最初に公式から取得します（`git clone` を使う場合はルートの README を参照）。

```bash
source /opt/ros/jazzy/setup.bash
vcs import src < crane_x7.repos
rosdep install --from-paths src/crane_x7_ros src/crane_x7_description --ignore-src -r -y
sudo apt install ros-jazzy-rqt-plot ros-jazzy-gz-ros2-control
colcon build --symlink-install
source install/setup.bash
```

CRANE-X7 の依存パッケージのうち `src/crane_x7_ros/` は同梱、`src/crane_x7_description/` は
ライセンスの都合で `crane_x7.repos` から取得します。取得元・固定コミット・ローカル修正は
[THIRD_PARTY.md](THIRD_PARTY.md) を参照してください。

## 起動

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ./src/arm_control/simulation/manual_activity.launch.py
```

Gazebo、RViz、活動度・眠気ノード、LEDノード、グラフ、LEDの画面、睡眠表現が起動します。
起動後、関節情報とMoveItの準備ができたら、睡眠姿勢に近い待機姿勢
（肩20°・肘−120°・手首−80°、先端は下向き）へ一度移動して待機します。
静止状態から約30秒で眠気が0.6に達して `drowsy` になり、MoveItで頭を下げます。
到達後は6秒に1回うとうとします（肩をだんだん速く3°沈め、0.8秒で中心を1.5°越えて戻し、ゆっくり中心へ）。
手首を逆向きに動かして先端を下向きに保ちます。
約63秒で0.85に達して `asleep` になると、うとうとの1回を終えて、肩をゆっくり2°上下させて呼吸します（LEDも呼吸に合わせて明暗）。
別端末から `ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"` を数秒送ると、眠気が0.4未満で `awake` に戻り、元の姿勢へ戻ります。
`nod:=false` で表現を無効化できます。終了は起動端末で Ctrl+C を押します。
実機用ドライバは起動しません。現在の表現ノードはGazebo専用です。

```text
/joint_states → activity_monitor.py → /activity → drowsiness_node.py → /drowsiness, /sleep_state
                       ↑                              /wake ──┘                       ↓
  /expression_active, /expression_joint_velocity ← sleep_expression.py → MoveIt / 関節軌道
```

眠気は活動度が高いと増加が遅くなり、`/wake`（手振り1回分）の刺激で下がります。
`led_node.py` は `/sleep_state` と `/drowsiness` から LED の明るさ（0〜1）を作り、`/led_brightness` に配信します。
起きている間は常に点灯、うとうと中は眠いほど暗く（0.8→0.3）ときどきまばたき（3〜6秒おき）、
眠っている間は約4秒周期で0.05〜0.4をゆっくり往復します。グラフに `LED` として表示されます。
実際の LED はマイコン（STM32）が光らせます。マイコン側は別の担当で、こちらは `led_serial_node.py` が明るさをシリアルで送るまで
（launch に `led_port:=/dev/ttyACM0`）。形式は [LED_SERIAL.md](LED_SERIAL.md)（マイコン担当とは未合意の案、実物での確認はまだ）。
LED がなくても、`simulation/led_viewer.py` の画面で丸いLEDがその明るさで光ります（下の帯は直近10秒の明るさ）。
手動launchで一緒に起動し、`led_view:=false` で止められます。Gazebo なしで光り方だけを見るときは次を使います
（眠気ノード・LEDノード・画面だけ。既定の `k_up:=0.1` で約9秒でうとうと、約19秒で眠る）。

```bash
ros2 launch ./src/arm_control/simulation/led_demo.launch.py
```

起こすときは別端末で `export ROS_DOMAIN_ID=87` のあと `ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"` を送ります。
手動launchとは同時に起動できません（同じ domain で眠気ノードが2つになるため）。
書類追従は未実装です。
`drowsiness_expression.py` は以前の肩のみを動かす表現で、通常起動では `sleep_expression.py` を使います。

別端末で確認する場合は ROS 環境を読み込み、`export ROS_DOMAIN_ID=87` を設定してください。
詳細なパラメータ・GUIなしの起動・シミュレーション実測方法は
[simulation/README.md](simulation/README.md) にあります。

## 実機の角度・活動度・眠気を観測する

`crane_x7_ros`で実機の睡眠表現を動かす準備と操作は
[実機動作の手順](HARDWARE_MOTION.md) を参照してください。
2026-11-30 に実機（RealSense付き）で「待機→揺れ→静止→`/wake` で復帰」を確認し、続けて3回再現しました。
**その後 RealSense を外してウェブカメラを先端に付けることになりました。** 実機launchの衝突モデルは
D435付きのままなので、ウェブカメラの形と位置をモデルに入れるまで実機の動作を開始しないでください。
起動後はユーザーが開始サービスを操作するまで待機します。

実機の関節情報から活動度・眠気だけを見る場合は
[実機の観測手順](HARDWARE_OBSERVATION.md) を参照してください。
このフォルダだけで実機から読み取る場合は次を使用します（ROS 2 JazzyとDYNAMIXEL SDKが必要）。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=88
ros2 launch ./src/arm_control/hardware_readonly.launch.py port:=/dev/ttyUSB0
# 実機なしで試す場合は末尾に source:=mock を追加
```

通常の制御ドライバは起動せず、読み取り専用接続→活動度→眠気の3ノードを起動します。
トルク・位置指令・設定の書き換えを行いません。事前の支持・接続確認は上記手順書を参照。
すでに配信中の関節情報だけを受け取る場合は `hardware_observation.launch.py` を使用します。
実機試験は未実施です。

## 手振りで起こす（内蔵カメラで試す）

カメラの前で手を振ると、手振りの間 0.5 秒ごとに `/wake` を出して眠気を下げます。
直近の手首の位置から「いちばん大きく揺れている向き」を求め、その向きで動きが向きを変えた回数（切り返し）を数えます。
1.5 秒以内に 2 回、かつ画面幅の約 8% 以上戻ったら手振りとみなします（`wave_detector.py`）。
左右・上下・斜めのどの向きに振っても同じように数えるので、カメラが回って付いていても使えます。
確認用の画像では、手首の四角を通る白い線がその向きです。
カメラ（アームの先端）が動いたときは、背景の動きを画像から測って引くので、止まっている手を手振りと数えません
（`compensate_camera:=false` のパラメータで切って比べられます）。手が背景よりカメラに近いと一部が残ります（視差）。
さらに、アームが動いている間（`/expression_active` が True か、関節の速さが 0.05 rad/s 超）は数えず、
止まってから 0.5 秒後に数え直します。このとき確認用の画像の上端は青になります。drowsy の揺れの最中は手振りで起きません。
今はノートPCの内蔵カメラで試せます。本番はアーム先端のウェブカメラ（2026-11-30 決定）で、
`device:=N`（`/dev/videoN`）で切り替えます。RealSense と深度の条件（手が机から浮いているか）は使わないことになりました。

MediaPipe は専用の venv に入れます（ROS は `--system-site-packages` で使い、NumPy は ROS と同じ 1.26.4 に固定）。
画像は cv_bridge を使わずに自前で変換します。初回だけ、リポジトリのルートで次を実行します。

```bash
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv-mediapipe
touch .venv-mediapipe/COLCON_IGNORE
printf 'numpy==1.26.4\n' > .venv-mediapipe/constraints.txt
.venv-mediapipe/bin/python -m pip install -c .venv-mediapipe/constraints.txt mediapipe==1.2.3 opencv-contrib-python==4.11.0.86
mkdir -p models
curl -o models/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
```

`opencv-contrib-python` を 4.11 にするのは、それより新しい版が NumPy 2 を必要とするためです。
`.venv-mediapipe/` と `models/` はコミット対象外です。

起動（内蔵カメラ・手振り判定・眠気ノード・確認用の画像表示。アームは動かしません）:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ./src/arm_control/wave_webcam.launch.py k_up:=0.3
```

`k_up:=0.3` にすると約 6 秒で asleep になります（既定は 0.03）。ただし眠くなる力も10倍なので、
起こすには **3 秒以上続けて** 振ります。2 秒ほど（`/wake` 4回）では眠気が約 0.55 までしか下がらず、
起床の 0.4 未満に届きません（2026-11-30 に実際にこうなった）。既定の 0.03 なら約 2 秒で起きます。
画像の上端が緑なら手振り中、灰ならなし。手首には四角が付きます。
カメラの画像は既定で 320×240 です。640×480（1枚 0.92 MB）にすると Fast DDS の共有メモリの上限（既定 0.5 MB）を超え、
判定ノードに届くのが約 7 コマ/秒に落ちて画面が固まります。判定ノードは 5 秒ごとに受け取ったコマ数と処理時間をログに出します。
別の端末で `ros2 topic echo /sleep_state` や `ros2 topic echo /wake` を見るときは、同じ `ROS_DOMAIN_ID` にします。

## テスト

ロボットを動かさずに実行できます。リポジトリのルートで実行してください。

```bash
source /opt/ros/jazzy/setup.bash
python3 -m unittest discover -s src/arm_control/tests -v
python3 src/arm_control/simulation/test_drowsiness.py
python3 src/arm_control/simulation/test_drowsiness_expression.py
python3 src/arm_control/simulation/test_sleep_expression.py
```

`simulation/verify_*.py` は起動中のGazeboで関節を動かす検証です。
生成される `simulation/results/`、ワークスペースの `build/`・`install/`・`log/` はコミット対象外です。

## 引き継ぎ資料

- [HANDOFF_drowsiness.md](HANDOFF_drowsiness.md): 実装・検証の引き継ぎ
- [AGENT.md](AGENT.md): 設計方針・合意事項・進め方の記録（一部は以前の表現の説明）
- [README_ros2_ws.md](README_ros2_ws.md): 移行前のREADMEの記録

## エージェントと作業を続ける

Codex や Claude Code で、このリポジトリのルートを作業フォルダとして開いてください。
ルートの `AGENTS.md` が、アーム作業の指示・設計・引き継ぎ資料への入口です。
`src/arm_control/` から開始する場合も、そのフォルダの `AGENTS.md` に同じ案内があります。
保存した設計・進め方は資料で引き継ぎます。チャット全文や、このチャットの作業フォルダの設定はファイルコピーでは移りません。
