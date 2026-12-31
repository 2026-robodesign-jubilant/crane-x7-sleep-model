# crane-x7-sleep-model

眠気を持つマニピュレータ。CRANE-X7 が時間とともにうとうとし、手を振ると起きる ROS 2（Jazzy）の睡眠モデルです。
授業「ロボット設計製作論」（2026 年度）のチーム Jubilant の一部として開発しました。

設計の軸は「状態 → パラメータ → 動作」です。関節の動きから活動度を求め、連続的な眠気を更新し、
眠気から決めた状態（起きている・うとうと・眠る）に応じてアームの表現動作と LED の明るさを生成します。

```text
/joint_states → activity_monitor → /activity → drowsiness_node → /drowsiness, /sleep_state
                                    /wake（手振り）──┘                 ├──→ sleep_expression → MoveIt / 関節軌道
                                                                        └──→ led_node → /led_brightness → STM32
```

各機能は ROS 2 トピック（`/wake`・`/sleep_state`・`/led_brightness` など）だけでつながっています。
全体をまとめて動かすだけでなく、**眠気モデルだけ・手振り検出だけ・LED だけ**を単体で試したり、別のロボットへ組み込んだりできます。

| 状態 | 条件 | 動き | LED の明るさ（`/led_brightness`） |
|---|---|---|---|
| 起きている（awake） | 起動時、または眠気 0.4 未満 | 待機姿勢 | 常に点灯（1.0） |
| うとうと（drowsy） | 眠気 0.6 以上（静止から約 30 秒） | 先端を真下から 15° 前向きにしてゆっくり沈み、素早く戻る | 眠いほど暗く（0.8→0.3）、ときどきまばたき |
| 眠る（asleep） | 眠気 0.85 以上（約 63 秒） | 睡眠姿勢で肩をゆっくり 2° 上下させる呼吸モーション | 約 4 秒周期の呼吸（体の呼吸 `/breath` に連動） |

手振り（`/wake`）を受け取るたびに眠気が下がり、深く眠っているときは約 2 秒振り続けると起きます。
ほかの部分とつなぐときのトピック・型・サービスの一覧は
[src/arm_control/README.md の「ノードとトピックの構成」](src/arm_control/README.md#ノードとトピックの構成統合用) を参照してください。

## 機能ごとの使い方と単体での起動方法

どのコマンドも、事前にワークスペースの環境を読み込んでから実行します。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

| 機能 | 主なノード | 使う主なトピック（入力 → 出力） | CRANE-X7 への依存 |
|---|---|---|---|
| 1. 眠気モデル | `activity_monitor.py`, `drowsiness_node.py` | `/joint_states`, `/wake` → `/activity`, `/drowsiness`, `/sleep_state` | なし（`/joint_states` があれば動く） |
| 2. 手振り検出 | `webcam_publisher.py`（または `realsense2_camera`）, `wave_wake_node.py` | カメラ画像 → `/wake`, `/wave/waving`, `/wave/debug_image` | なし（カメラだけで動く） |
| 3. LED 表現 | `led_node.py`, `led_serial_node.py`, `simulation/led_viewer.py` | `/sleep_state`, `/drowsiness`, `/breath` → `/led_brightness` → シリアル | なし |
| 4. 睡眠表現 | `sleep_expression.py`, `hardware_sleep_expression.py`, `sleep_motion_server.py` | `/sleep_state`, `/drowsiness`, `/joint_states` → MoveIt / 関節軌道 | あり（CRANE-X7 専用） |

### 1. 眠気モデル（活動度・眠気・状態の判定）

ロボットやカメラなしで、状態遷移の計算だけを単体で動かせます。別ロボットに流用する場合は `/joint_states` と `/wake` をつなぎ、`/sleep_state` を購読してください。

```bash
# 端末 1：眠気ノードだけを起動（k_up:=0.3 にすると約 6 秒で asleep）
ros2 run arm_control drowsiness_node.py --ros-args -p k_up:=0.3

# 端末 2：状態と眠気を確認
ros2 topic echo /sleep_state

# 端末 3：手振りの代わりに /wake を送信（2〜3 秒で Ctrl+C）
ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"
```

関節の動きから活動度も計算する場合は、別端末で `activity_monitor.py` も起動します。
実機なしで模擬の関節入力とセットで試すには次を使います。

```bash
ros2 launch arm_control hardware_readonly.launch.py source:=mock
```

### 2. 手振り検出（カメラ → `/wake`）

カメラ画像から MediaPipe で手首の切り返し回数を数え、手振り中に 0.5 秒ごと `/wake` を出します。
初回のみ MediaPipe 用の venv（`.venv-mediapipe/`）と手のモデル（`models/hand_landmarker.task`）の作成が必要です
（手順は [src/arm_control/README.md の「手振りで起こす」](src/arm_control/README.md#手振りで起こす内蔵カメラで試す)）。

```bash
# ノート PC の内蔵カメラで単体テスト（眠気ノード＋確認画面つき）
ros2 launch arm_control wave_webcam.launch.py k_up:=0.3

# アーム先端の RealSense（realsense2_camera 経由）で単体テスト
ros2 launch arm_control wave_realsense.launch.py k_up:=0.3

# すでに動いているシミュレーション・実機・別モジュールのカメラと併用する場合
# （眠気ノードを重複させないため drowsiness:=false を付ける）
ros2 launch arm_control wave_realsense.launch.py camera:=external drowsiness:=false
```

### 3. LED 表現（状態・眠気 → 明るさ → STM32 シリアル）

Gazebo や実機なしで、LED の光り方（点灯・減光・まばたき・呼吸）だけを画面または STM32 実機で確認できます。

```bash
# 画面の丸い LED で確認（眠気ノード＋LED ノード＋LED 画面。ROS_DOMAIN_ID=87）
ros2 launch arm_control led_demo.launch.py

# STM32 マイコン（/dev/ttyACM0）へ明るさをシリアル送信する場合
ros2 launch arm_control led_demo.launch.py led_port:=/dev/ttyACM0
```

すでに `/sleep_state` と `/drowsiness` が流れている環境へ LED だけ足す場合は、ノードを個別に起動します。

```bash
ros2 run arm_control led_node.py
ros2 run arm_control led_serial_node.py --ros-args -p port:=/dev/ttyACM0
```

マイコンとのシリアル通信形式は [src/arm_control/LED_SERIAL.md](src/arm_control/LED_SERIAL.md) を参照してください。

### 4. 睡眠表現（CRANE-X7 専用）

シミュレーション・実機・チーム BT（Behavior Tree）統合の 3 つの入口があります。

- **シミュレーション（Gazebo + RViz + グラフ + LED 画面）**
  ```bash
  ros2 launch arm_control manual_activity.launch.py
  ```
  約 30 秒でうとうと、約 63 秒で眠り（呼吸）に入ります。起こすときは別端末で次を実行し、2〜3 秒で Ctrl+C を押します。
  ```bash
  source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=87 && ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"
  ```
- **実機（CRANE-X7 本体）**
  安全確認と開始サービス（`/sleep_expression/enable`）の操作が必要です。起動前に必ず [src/arm_control/HARDWARE_MOTION.md](src/arm_control/HARDWARE_MOTION.md) を確認してください。
  ```bash
  export ROS_DOMAIN_ID=88
  ros2 launch arm_control hardware_activity.launch.py
  ```
- **チーム BT 統合（スキル `sleep_motion`）**
  チームのロボット launch（MoveIt・D435 を含む）と併用する入口です。詳細は [src/arm_control/README.md の「チームの BT から使う」](src/arm_control/README.md#チームの-bt-から使うsleep_motion) を参照してください。
  ```bash
  ros2 launch arm_control sleep_model.launch.py camera_model_confirmed:=true
  ```

## いまの状態（2026-12-20 時点の確認範囲）

| できること | 確かめた範囲 |
|---|---|
| 眠気の計算と、うとうと → 眠る（呼吸）→ 手振りの代わり（`/wake`）で起きる | シミュレーション（Gazebo）で動作確認済み |
| 実機の睡眠表現 | 2026-11-30 に実機で「待機 → 揺れ → 静止 → `/wake` で復帰」を 3 回再現。2026-12-14 に RealSense＋ライト構成で「待機 → うとうと → 呼吸 → RealSense 手振りで復帰」を確認（`realsense2_camera` 経由・パッケージ化後の実機再確認は未実施） |
| チームの BT から呼ぶスキル `sleep_motion` | 2026-12-19 に追加。チームの木で、ロボット無しの模擬で「眠る → 起こす」「眠気モーションの途中で紙を置く」が通った（[robodesign2026_jubilant の評価の記録](https://github.com/2026-robodesign-jubilant/robodesign2026_jubilant/blob/main/docs/integration/full_flow_evaluation.md)） |
| LED の明るさをマイコンへ送る | 2026-12-07 に STM32 マイコンの実物（[micon_for_light](https://github.com/2026-robodesign-jubilant/micon_for_light)）で確認。チームの launch（`full.launch.py`）では未有効化 |

関連するリポジトリ：チーム全体の動かし方は [robodesign2026_jubilant](https://github.com/2026-robodesign-jubilant/robodesign2026_jubilant)、
ライトの回路とマイコンは [micon_for_light](https://github.com/2026-robodesign-jubilant/micon_for_light)、先端の固定パーツは [hardware](https://github.com/2026-robodesign-jubilant/hardware)。

## リポジトリ構成と資料の案内

| パス | 内容 | ライセンス |
|---|---|---|
| `src/arm_control/` | ROS 2 パッケージ `arm_control`。自作の活動度・眠気・睡眠表現ノード、launch、テスト、資料 | BSD 3-Clause（ルートの `LICENSE`）。公式の launch を元にした `launch/hardware_control.launch.py` と `launch/gazebo_with_table.launch.py` だけ Apache License 2.0 |
| `src/crane_x7_ros/` | [rt-net/crane_x7_ros](https://github.com/rt-net/crane_x7_ros) の Git サブモジュール（公式のまま。書き換えない） | Apache License 2.0（サブモジュール内の `LICENSE`） |
| `src/crane_x7_description/` | **同梱しない**。`crane_x7.repos` で [rt-net/crane_x7_description](https://github.com/rt-net/crane_x7_description) を取得 | RT Corporation 非商用使用許諾規約 |

ほかのモジュールと 1 つのワークスペースへまとめるときは、パッケージ `arm_control`（`src/arm_control/`）だけを持ち込み、`crane_x7_ros` は統合先のものを使えます。

主な資料：

- [src/arm_control/README.md](src/arm_control/README.md) — トピック・サービス一覧、launch 一覧、手振り用 venv セットアップ、チーム BT 連携
- [src/arm_control/HARDWARE_MOTION.md](src/arm_control/HARDWARE_MOTION.md) — 実機で睡眠表現を動かす手順と安全上の注意
- [src/arm_control/HARDWARE_OBSERVATION.md](src/arm_control/HARDWARE_OBSERVATION.md) — 実機の角度・活動度・眠気を読み取り専用で観測する手順
- [src/arm_control/LED_SERIAL.md](src/arm_control/LED_SERIAL.md) — STM32 マイコンへのシリアル通信仕様
- [src/arm_control/THIRD_PARTY.md](src/arm_control/THIRD_PARTY.md) — 依存パッケージの固定コミットと公式 launch 由来のファイル
- [src/arm_control/AGENT.md](src/arm_control/AGENT.md) / [src/arm_control/HANDOFF_drowsiness.md](src/arm_control/HANDOFF_drowsiness.md) — 設計方針・開発経緯・引き継ぎメモ

## セットアップ

Ubuntu 24.04 / ROS 2 Jazzy / Gazebo / MoveIt 2 を使います。

```bash
git clone --recurse-submodules https://github.com/2026-robodesign-jubilant/crane-x7-sleep-model.git ~/crane-x7-sleep-model
cd ~/crane-x7-sleep-model
source /opt/ros/jazzy/setup.bash
```

`--recurse-submodules` を付けずに clone した場合や、`git pull` のあとに `src/crane_x7_ros/` が空・古い場合は、次を実行します。

```bash
git submodule update --init
```

`crane_x7_description` を取得します（RT Corporation の非商用使用許諾規約に同意のうえ使用してください）。

```bash
sudo apt install python3-vcstool
vcs import src < crane_x7.repos
```

vcstool を使わない場合は、同じコミットを `git` で取得できます。

```bash
git clone https://github.com/rt-net/crane_x7_description.git src/crane_x7_description
git -C src/crane_x7_description checkout 61865950f741f0d5a35e28eb0a7d2501cac86e7b
```

依存パッケージを入れてビルドします。

```bash
rosdep install --from-paths src --ignore-src -r -y
sudo apt install ros-jazzy-rqt-plot ros-jazzy-gz-ros2-control
colcon build --symlink-install
source install/setup.bash
```

### サブモジュールになる前の古いブランチへ切り替えるとき

`src/crane_x7_ros/` をサブモジュールにしたのは 2026-12-14 です。それより前のコミットや古いブランチへ切り替えるときは、先にサブモジュールを片付けてから切り替えます。

```bash
git submodule deinit -f src/crane_x7_ros
git switch <古いブランチ>
```

新しいブランチへ戻ったら `git submodule update --init` で戻します。

## テスト（画面・実機を起動しない）

```bash
source /opt/ros/jazzy/setup.bash
colcon test --packages-select arm_control
colcon test-result --verbose
```

個別のテストファイルを直接実行することもできます。

```bash
python3 -m unittest discover -s src/arm_control/tests -v
python3 src/arm_control/simulation/test_drowsiness.py
python3 src/arm_control/simulation/test_sleep_expression.py
```
