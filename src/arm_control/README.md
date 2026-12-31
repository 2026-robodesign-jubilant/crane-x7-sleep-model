# CRANE-X7 の活動度・眠気・睡眠表現

関節の活動度から眠気を更新し、CRANE-X7 が下を向いてゆっくり揺れる ROS 2 シミュレーションです。
旧ワークスペースからチームリポジトリを経て、このリポジトリへ移しました（2026-11-16）。
このフォルダは ROS 2 パッケージ `arm_control`（ament_cmake）です。ビルドすると、どのフォルダからでも
`ros2 launch arm_control <名前>.launch.py` と `ros2 run arm_control <名前>.py` で起動できます。
ノードは Python スクリプトのままで、launch は `launch/` にあります。
機能ごとの概要と単体での起動方法は、ルートの [README.md](../../README.md#機能ごとの使い方と単体での起動方法) にまとめています。
`colcon build --symlink-install` なら、スクリプトや launch の書き換えはビルドし直さずに反映されます。
スクリプトや launch を新しく足したときは、スクリプトを `CMakeLists.txt` に書いてビルドし直します。

## launch ファイル一覧

| launch ファイル | 用途 |
|---|---|
| `manual_activity.launch.py` | シミュレーション一式（Gazebo・RViz・活動度・眠気・LED・グラフ・睡眠表現。`ROS_DOMAIN_ID=87`） |
| `activity_check.launch.py` | GUI なしの Gazebo で活動度・眠気だけを確認 |
| `led_demo.launch.py` | Gazebo なしで眠気＋LED 画面（＋任意で STM32 シリアル）を確認（`ROS_DOMAIN_ID=87`） |
| `wave_webcam.launch.py` | 内蔵カメラ（または `/dev/videoN`）で手振り検出→`/wake`（`drowsiness:=false` で他 launch と併用可） |
| `wave_realsense.launch.py` | RealSense（`realsense2_camera` 経由）で手振り検出→`/wake`（`camera:=external` で共有カメラ受信） |
| `sleep_model.launch.py` | チーム BT 統合用（活動度・眠気・LED・手振り・`sleep_motion` スキル。**※現状 BT からはまともに動かせない・未完**） |
| `hardware_activity.launch.py` | 実機一式（ドライバ・MoveIt・活動度・眠気・LED・実機睡眠表現。開始サービスで動作開始） |
| `hardware_preview.launch.py` | 実機の現在角度を RViz で読み取り専用プレビュー（ドライバ・MoveIt は起動しない） |
| `hardware_readonly.launch.py` | 実機から読み取り専用で角度→活動度→眠気を観測（`source:=mock` で実機なし実行可） |
| `hardware_observation.launch.py` | 既に配信中の `/joint_states` から活動度・眠気だけを別名前空間で観測 |
| `hardware_control.launch.py` | 公式 `crane_x7_control.launch.py` に `control_update_rate` を足した内部用 launch |
| `gazebo_with_table.launch.py` | 公式 `crane_x7_with_table.launch.py` に `gazebo_gui` を足した内部用 launch |

## セットアップ

Ubuntu 24.04 / ROS 2 Jazzy と Gazebo、MoveIt 2 を使用します。
以下はこのリポジトリのルートで実行してください。
`crane_x7_ros` はサブモジュール、`crane_x7_description` は同梱していないので、最初に両方を取得します（`git clone` を使う場合はルートの README を参照）。

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init
vcs import src < crane_x7.repos
rosdep install --from-paths src --ignore-src -r -y
sudo apt install ros-jazzy-rqt-plot ros-jazzy-gz-ros2-control
colcon build --symlink-install
source install/setup.bash
```

CRANE-X7 の依存パッケージのうち `src/crane_x7_ros/` は公式の Git サブモジュール（書き換えない）、`src/crane_x7_description/` は
ライセンスの都合で `crane_x7.repos` から取得します。取得元・固定コミット・公式の launch を元にした自作 launch は
[THIRD_PARTY.md](THIRD_PARTY.md) を参照してください。

## 起動

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_control manual_activity.launch.py
```

Gazebo、RViz、活動度・眠気ノード、LEDノード、グラフ、LEDの画面、睡眠表現が起動します。
起動後、関節情報とMoveItの準備ができたら、睡眠姿勢に近い待機姿勢
（肩10°・肘−115°・手首−60°、手先の回転0°、先端は真下から15°前向き）へ一度移動して待機します。
静止状態から約30秒で眠気が0.6に達して `drowsy` になり、MoveItで睡眠姿勢（肩0°・肘−105°・手首−60°）へ移ります。
到達後は6秒に1回うとうとします（肩をだんだん速く3°沈め、0.8秒で中心を1.5°越えて戻し、ゆっくり中心へ）。
手首を逆向きに動かして先端を下向きに保ちます。
約63秒で0.85に達して `asleep` になると、うとうとの1回を終えて、肩をゆっくり2°上下させて呼吸します（LEDも呼吸に合わせて明暗）。
別端末から `ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"` を数秒送ると、眠気が0.4未満で `awake` に戻り、元の姿勢へ戻ります。
実機と同じ先端の箱（RealSense・ライト・指）も MoveIt に入り、RViz に表示されます（Gazebo の画面には出ません。`tip_model:=false` で外せます）。
`nod:=false` で表現を無効化できます。終了は起動端末で Ctrl+C を押します。
実機用ドライバは起動しません。現在の表現ノードはGazebo専用です。

ノードとトピックのつながりは下の「[ノードとトピックの構成](#ノードとトピックの構成統合用)」にまとめています。

眠気は活動度が高いと増加が遅くなり、`/wake`（手振り1回分）の刺激で下がります。
`led_node.py` は `/sleep_state` と `/drowsiness` から LED の明るさ（0〜1）を作り、`/led_brightness` に配信します。
起きている間は常に点灯、うとうと中は眠いほど暗く（0.8→0.3）ときどきまばたき（3〜6秒おき）、
眠っている間は約4秒周期で0.05〜0.4をゆっくり往復します。グラフに `LED` として表示されます。
実際の LED はマイコン（STM32。プログラムは [micon_for_light](https://github.com/2026-robodesign-jubilant/micon_for_light)）が光らせます。こちらは `led_serial_node.py` が明るさをシリアルで送ります
（launch に `led_port:=/dev/ttyACM0`）。形式は [LED_SERIAL.md](LED_SERIAL.md)（2026-12-07 に実物の STM32 で動作確認済み）。
LED がなくても、`simulation/led_viewer.py` の画面で丸いLEDがその明るさで光ります（下の帯は直近10秒の明るさ）。
手動launchで一緒に起動し、`led_view:=false` で止められます。Gazebo なしで光り方だけを見るときは次を使います
（眠気ノード・LEDノード・画面だけ。既定の `k_up:=0.1` で約9秒でうとうと、約19秒で眠る）。

```bash
ros2 launch arm_control led_demo.launch.py
```

起こすときは別端末で `export ROS_DOMAIN_ID=87` のあと `ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"` を送ります。
手動launchとは同時に起動できません（同じ domain で眠気ノードが2つになるため）。
書類追従は未実装です。
`drowsiness_expression.py` は以前の肩のみを動かす表現で、通常起動では `sleep_expression.py` を使います。

別端末で確認する場合は ROS 環境を読み込み、`export ROS_DOMAIN_ID=87` を設定してください。
詳細なパラメータ・GUIなしの起動・シミュレーション実測方法は
[simulation/README.md](simulation/README.md) にあります。

## ノードとトピックの構成（統合用）

ほかの担当の部分とつなぐための一覧です（2026-12-07 時点のコード）。
表のノードは、ファイル名から `.py` を省いて書いています。
トピック名はほとんどが絶対名（`/` から始まる名前）です。カメラ画像の出口（`webcam_publisher` の `image_raw`）と
受け口（`wave_wake_node` の `image`）だけは相対名で、launch でつないでいます。つなぐ先は launch の `camera:=` で決まります
（`webcam` は `/webcam/image_raw`、`realsense` と `external` は `/camera/camera/color/image_raw`。`image_topic:=` で変えられます）。
統合先でほかのモジュールが `realsense2_camera` を動かしているときは `camera:=external` にして、カメラのノードを2つにしないでください。

```text
 webcam_publisher.py（または realsense2_camera）
   | /webcam/image_raw              ros2_control（joint_state_broadcaster）
   | （/camera/camera/color/image_raw）| /joint_states
   v                                v
 wave_wake_node.py                activity_monitor.py
   | /wake                          | /activity
   +---------------+----------------+
                   v
           drowsiness_node.py
                   | /drowsiness, /sleep_state
          +--------+-----------------+
          v                          v
 sleep_expression.py --/breath--> led_node.py
   | 関節軌道（アクション）          | /led_brightness
   v                                 v
 ros2_control・MoveIt             led_serial_node.py --USBシリアル--> STM32（LED）
```

図では省いた線が3本あります。主に、アーム自身の動きを「人に動かされた」「手を振られた」と誤って数えないためです。

- `/joint_states` は `activity_monitor.py` のほか、`wave_wake_node.py`（アームが動いている間は手振りを数えない）と
  `sleep_expression.py`（今の姿勢から軌道を作る）も受け取ります。
- `sleep_expression.py` は、表現でアームを動かしている間 `/expression_active` に True を出します
  （呼吸は小さくゆっくりなので出しません）。受け取るのは `activity_monitor.py` と `wave_wake_node.py` です。
- `sleep_expression.py` は動かしている関節の指令角速度を `/expression_joint_velocity` に出します。
  `activity_monitor.py` は、その分を実測の速さから引きます。

### トピック

| トピック | 型 | 出すノード | 受け取るノード | 中身 |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | ros2_control（観測用の `readonly_joint_states` は `/hardware_observation/joint_states` に出す） | `activity_monitor`、`wave_wake_node`、`sleep_expression` | 関節の角度・速さ。受け取る側は sensor_data QoS（best effort） |
| `/webcam/image_raw` | `sensor_msgs/Image` | `webcam_publisher` | `wave_wake_node`（launch で `image` を付け替え） | カメラ画像（bgr8、既定 320×240・30 コマ/秒）。sensor_data QoS |
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | `realsense2_camera`（`camera:=realsense` で起動。`external` では起動済みのもの） | `wave_wake_node`（launch で `image` を付け替え） | RealSense のカラー画像（rgb8、424×240・30 コマ/秒。深度・赤外は止める）。2026-12-18 追加、実物では未確認 |
| `/wake` | `std_msgs/Empty` | `wave_wake_node` | `drowsiness_node` | 手振り1回分の刺激（値はなし）。手を振っている間 0.5 秒ごとに出し、届いた回数で眠気を下げる |
| `/activity` | `std_msgs/Float32` | `activity_monitor` | `drowsiness_node` | 活動度 0〜1。`/joint_states` が届くたびに出す |
| `/drowsiness` | `std_msgs/Float32` | `drowsiness_node` | `sleep_expression`、`led_node` | 眠気 0〜1。20 Hz |
| `/sleep_state` | `std_msgs/String` | `drowsiness_node` | `sleep_expression`、`led_node` | `awake`・`drowsy`・`asleep` のどれか。変わったときだけでなく 20 Hz で出し続ける |
| `/expression_active` | `std_msgs/Bool` | `sleep_expression` | `activity_monitor`、`wave_wake_node` | 表現でアームを動かしている間 True（呼吸は除く） |
| `/expression_joint_velocity` | `sensor_msgs/JointState` | `sleep_expression` | `activity_monitor` | 表現の指令角速度（`name` と `velocity` だけを使う） |
| `/breath` | `std_msgs/Float32` | `sleep_expression` | `led_node` | 眠っている間の呼吸で吸い込んだ量 0〜1。呼吸1回が終わると 0 |
| `/led_brightness` | `std_msgs/Float32` | `led_node` | `led_serial_node`、`led_viewer`（`simulation/`） | LED の明るさ 0〜1。50 Hz。シリアルの形式は [LED_SERIAL.md](LED_SERIAL.md) |
| `/wave/waving` | `std_msgs/Bool` | `wave_wake_node` | （確認用） | 手振り中かどうか |
| `/wave/debug_image` | `sensor_msgs/Image` | `wave_wake_node` | `rqt_image_view` | 手首の位置と判定を描いた確認用の画像 |

### アクション・サービス

| 名前 | 型 | 使うノード | 相手 | 用途 |
|---|---|---|---|---|
| `/crane_x7_arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `sleep_expression` | ros2_control | 関節軌道を送ってアームを動かす |
| `/plan_kinematic_path` | `moveit_msgs/srv/GetMotionPlan` | `sleep_expression` | MoveIt（move_group） | 待機姿勢・睡眠姿勢への経路を作る |
| `/check_state_validity` | `moveit_msgs/srv/GetStateValidity` | `sleep_expression` | MoveIt（move_group） | 姿勢がぶつからないか確かめる |
| `/apply_planning_scene` | `moveit_msgs/srv/ApplyPlanningScene` | `hardware_sleep_expression`（実機用だけ） | MoveIt（move_group） | 衝突判定の対象に床を加える |
| `/sleep_expression/enable` | `std_srvs/srv/SetBool` | 人が呼ぶ（実機用だけ） | `hardware_sleep_expression` | 実機の表現を開始・停止する（[HARDWARE_MOTION.md](HARDWARE_MOTION.md)） |

実機用の `hardware_sleep_expression` も、動いているときのノード名は `sleep_expression` です（サービス名の `/sleep_expression/` はこのため）。
表のほかに、`sleep_expression` は関節の可動範囲を読み取るため、トピック `/robot_description`
（`std_msgs/String`、transient local）も受け取ります。

### つなぐときの約束

- **別の方法で起こしたい**（声をかける・触れるなど）ときは、`/wake` に `std_msgs/Empty` を出すだけで、
  `drowsiness_node` を変える必要はありません。1回出すと手振り1回分になります。
  刺激が続く間は 0.5 秒ごとに出すと、手振りと同じ効き方になります。
- **状態に合わせて何かしたい**（音・画面など）ときは、`/sleep_state` を受け取ります。
  状態を決めるのは `drowsiness_node` だけです。ほかのノードで眠気のしきい値を持たないでください。
- **アームを別の目的で動かすノードを足す**ときは注意が必要です。その動きを `activity_monitor` が「人に動かされた」と
  数えてしまい、動いている間は手振りの判定も止まります。また、同じコントローラへ2つのノードが軌道を送ると
  取り合いになります。事前に相談してください。
- `drowsiness_node` は同じ `ROS_DOMAIN_ID` 内で1つだけ起動します。シミュレーションの launch は `ROS_DOMAIN_ID` を 87 に固定しています。
- 手振り用（`wave_webcam.launch.py` / `wave_realsense.launch.py`）は既定で `drowsiness_node` も起動するため、
  実機用（`hardware_activity.launch.py`）やシミュレーション用（`manual_activity.launch.py`）と同時に動かすときは
  必ず `drowsiness:=false` を付けてください。チーム BT 統合では、これらをまとめて起動する `sleep_model.launch.py` を使います。
- 実機の観測だけの launch（`hardware_observation.launch.py`）は、トピックを `/hardware_observation/...` の下へ分けます。
  本番で動いているトピックとは混ざりません。

## チームの BT から使う（sleep_motion）

> **注意**：現状、チームの BT からはまともに動かせません（ロボット無しの模擬のみ確認済み）。
> 実際に睡眠モデルを動かす場合は、単体起動（`manual_activity.launch.py` または `hardware_activity.launch.py`）を使ってください。
> 以下は BT 連携向けに実装した仕様と入口の記録です。

チームの BT（[manipulator_BehaviorTreeController](https://github.com/2026-robodesign-jubilant/manipulator_BehaviorTreeController) の `bt_executor`）からは、
睡眠表現をスキル `sleep_motion` として呼びます（`sleep_motion_server.py`）。動作の中身は `hardware_sleep_expression.py` と同じで、
違うのは **BT に呼ばれている間だけ動く** ことです（`/sleep_state` の変化だけでは動きません）。

| | |
|---|---|
| 木からの呼び方 | `<RunSkill action_name="sleep_motion"/>`（アームを使うので `resource` は既定の `arm`） |
| 呼ばれたとき `awake` | 何もせずに成功 |
| `drowsy`・`asleep` | そのときの姿勢を覚えて頭を下げ、うとうと・呼吸をする（元と同じ） |
| 成功 | `/sleep_state` が `awake` に戻り、覚えた姿勢へ戻り終えた |
| 失敗 | 計画・衝突確認・軌道の実行に失敗した、入力（`/joint_states`・`/drowsiness`・`/sleep_state`）が `input_timeout`（3 秒）より長く途切れた、開始の条件（`~/enable` と同じ確認）がそろわない |
| 取り消し | 送っている `FollowJointTrajectory` の goal を取り消して、その場で止まる（元の姿勢へは戻らない） |

`launch/sleep_model.launch.py` は、チームの launch（ロボット・MoveIt・D435 を起動する）と一緒に使う入口です。
アームを動かさない `activity_monitor`・`drowsiness_node`・`led_node`（`led_port:=` があれば `led_serial_node`）と、
手振り（`wave_webcam.launch.py` を `camera:=external image_topic:=/camera/color/image_raw` で）、`sleep_motion_server.py` を起動します。
ロボット・Gazebo・`sleep_expression`・`hardware_sleep_expression` は起動しません。

```bash
# 実機（チームの robot.launch.py を起動したあと）
ros2 launch arm_control sleep_model.launch.py camera_model_confirmed:=true
# スキルを 1 つだけ試す（Ctrl-C で取り消せる）
ros2 action send_goal /sleep_motion manipulator_bt_msgs/action/RunSkill "{}" --feedback
```

- `sleep_motion_server.py` と、`sleep_expression.py`・`hardware_sleep_expression.py`（`manual_activity.launch.py`・`hardware_activity.launch.py`）を
  **同時に起動しない** でください（同じアームへ軌道を送ります）。`sleep_motion_server` の `~/enable` は受け付けません
- move_group が動いている必要があります（`/plan_kinematic_path`・`/check_state_validity`・`/apply_planning_scene` を使う）
- `add_floor`・`add_tip_boxes`（既定 true）で、床と先端の箱を MoveIt の計画の場面に足します。move_group はほかのスキルと共有なので、
  床が紙に押し付ける動きなどを妨げるときは `add_floor:=false` にします
- チームの URDF は D435 を持つ（`use_d435:=true`）ので、`camera_link` が先端の箱の中に入り、どの姿勢も「衝突している」になります。
  `sleep_model.launch.py` は `extra_touch_links:=[camera_link]` を既定にして、箱と `camera_link` の重なりを許しています（ノードの既定は空）
- モックの腕で試すときは `wave:=false hardware_plugin:=mock_components/GenericSystem camera_model_confirmed:=true`
- 単体で開発するときは、`crane_x7.repos` で `manipulator_BehaviorTreeController`（`manipulator_bt_py`）も取り込みます

## 実機の角度・活動度・眠気を観測する

`crane_x7_ros`で実機の睡眠表現を動かす準備と操作は
[実機動作の手順](HARDWARE_MOTION.md) を参照してください。
2026-11-30 に実機（RealSense付き）で「待機→揺れ→静止→`/wake` で復帰」を確認し、続けて3回再現しました。
**その後 RealSense を外し、先端にウェブカメラとライトを付けました。** 2026-12-14 に、その形を大きめの箱として
実機launchの衝突モデルに入れ、待機姿勢の角度も変えています。この構成での実機動作はまだ行っていません。
RVizで箱と実物を照合してから開始してください。
同日、カメラは RealSense に戻りました（先端は RealSense＋ライト）。箱はウェブカメラのときの見積もりのままです。
起動後はユーザーが開始サービスを操作するまで待機します。

実機の関節情報から活動度・眠気だけを見る場合は
[実機の観測手順](HARDWARE_OBSERVATION.md) を参照してください。
このフォルダだけで実機から読み取る場合は次を使用します（ROS 2 JazzyとDYNAMIXEL SDKが必要）。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=88
ros2 launch arm_control hardware_readonly.launch.py port:=/dev/ttyUSB0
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
今はノートPCの内蔵カメラで試せます。本番はアーム先端の RealSense のカラー画像を使います（2026-12-14 決定。同日、`device:=8` で手振りから起こせることを確認）。
RealSense は USB 3 のケーブルでつなぎます（USB 2 用のケーブルだと認識はされても画像が届きません）。
ウェブカメラなら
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
source install/setup.bash
ros2 launch arm_control wave_webcam.launch.py k_up:=0.3
```

venv（`.venv-mediapipe/`）と手のモデル（`models/`）は、起動したフォルダとワークスペースのルートから探します。
別の場所に置いたときは、環境変数 `ARM_CONTROL_ROOT` にその親フォルダを入れるか、`mediapipe_python:=`・`model_path:=` で指定します。
見つからないときは、何も起動せずに、無いものと場所を表示して止まります。
手振りノード（`wave_wake_node.py`）は venv の python で動かすので、`ros2 run` ではなくこの launch から起動します。

RealSense のカラー画像で試すときは、ROS 2 の公式ノード `realsense2_camera` 経由の launch を使います（2026-12-18 追加）。
カラーだけを 424×240・30 コマ/秒で `/camera/camera/color/image_raw` に出し、深度・赤外は止めます。`/dev/video` の番号を調べる必要はありません。

```bash
ros2 launch arm_control wave_realsense.launch.py k_up:=0.3
```

ほかで `realsense2_camera` がすでに動いているときは、`camera:=external` を付けます。カメラのノードは起動せず、
その画像（既定は `/camera/camera/color/image_raw`、`image_topic:=` で変更）を受け取るだけになります。
その場合、画像の大きさは起動した側の設定で決まります。1枚が 0.5 MB を超えると届くコマ数が落ちるので、手振りノードが警告を出します。

```bash
ros2 launch arm_control wave_realsense.launch.py camera:=external drowsiness:=false
```

この経路は、模擬の画像で手振りノードまで届くことだけを確認していて、RealSense の実物ではまだ動かしていません。
うまくいかないときは、2026-12-14 に実物で確認済みの、`/dev/video` を直接開く方法に戻せます
（番号はつなぎ方で変わり、深度や赤外の番号を開くと固まります。両方を同時には使えません）。

```bash
ros2 launch arm_control wave_webcam.launch.py device:=8 width:=424 height:=240 k_up:=0.3
```

実機やシミュレーションの launch と一緒に動かすときは、同じ `ROS_DOMAIN_ID` で `drowsiness:=false` を付けます
（眠気ノードを2つにしないため。`k_up` は効きません）。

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
