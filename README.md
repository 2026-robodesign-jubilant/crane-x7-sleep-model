# crane-x7-sleep-model

> **チームの統合で使っている最新版は、ブランチ [`feat/wave-realsense-ros`](https://github.com/2026-robodesign-jubilant/crane-x7-sleep-model/tree/feat/wave-realsense-ros) にあります（2026-12-20 時点）。**
> この `main` は 2026-12-14 時点の内容で、次のものは入っていません。
>
> - チームの BT から呼ぶスキル `sleep_motion` と、チーム用の launch（`sleep_model.launch.py`）
> - ROS 2 パッケージ `arm_control` としてのビルド（`ros2 launch arm_control ...` で起動できる）
> - アーム先端の RealSense で手振りを検出する launch（`wave_realsense.launch.py`）
> - `crane_x7_ros` を、同梱からサブモジュールに変更
>
> ブランチが `main` に入ったら、この注意書きは消します。

眠気を持つマニピュレータ。CRANE-X7 が時間とともにうとうとし、手を振ると起きる ROS 2（Jazzy）の睡眠モデルです。
授業「ロボット設計製作論」（2026 年度）のチーム Jubilant の一部として開発しています。

設計の軸は「状態 → パラメータ → 動作」です。関節の動きから活動度を求め、連続的な眠気を更新し、
眠気から決めた状態（起きている・うとうと・眠る）に応じて表現動作を生成します。

```text
/joint_states → activity_monitor → /activity → drowsiness_node → /drowsiness, /sleep_state
                                    /wake（手振り1回分）──┘                         ↓
                                                         sleep_expression → MoveIt / 関節軌道
```

ほかの部分とつなぐときのトピック・型・サービスの一覧は
[src/arm_control/README.md の「ノードとトピックの構成」](src/arm_control/README.md#ノードとトピックの構成統合用) にあります。

| 状態 | 条件 | 動き | LED の明るさ（`/led_brightness`） |
|---|---|---|---|
| 起きている（awake） | 起動時、または眠気 0.4 未満 | 待機姿勢 | 常に点灯 |
| うとうと（drowsy） | 眠気 0.6 以上（静止から約 30 秒） | 先端を真下に向けて頭をゆっくり上下 | 眠いほど暗く、ときどきまばたき |
| 眠る（asleep） | 眠気 0.85 以上（約 63 秒） | 睡眠姿勢で静止 | 約 4 秒周期の呼吸 |

手振り（`/wake`）を受け取るたびに眠気が下がり、深く眠っているときは約 2 秒振り続けると起きます。
手振りはカメラの画像と MediaPipe で検出します。アーム先端の RealSense は `realsense2_camera` 経由の
`src/arm_control/launch/wave_realsense.launch.py`（実物では未確認）、ノートPCのカメラは `wave_webcam.launch.py` です。
LED はマイコン（STM32。プログラムは [micon_for_light](https://github.com/2026-robodesign-jubilant/micon_for_light)）の PWM で光らせ、PC からシリアルで明るさを送ります
（形式は `src/arm_control/LED_SERIAL.md`。2026-12-07 に、マイコンの実物で光り方を確認）。

## いまの状態（2026-12-20）

| できること | 確かめた範囲 |
|---|---|
| 眠気の計算と、うとうと → 眠る → 手振りの代わり（`/wake`）で起きる | シミュレーション（Gazebo）で動く（下の「起動（シミュレーション）」） |
| 実機の睡眠表現 | 2026-11-30 に実機で「待機 → 揺れ → 静止 → `/wake` で復帰」を確認（3 回再現）。そのあと先端に付けるものを変えており、変えたあとの構成での実機動作はまだ（[src/arm_control/README.md](src/arm_control/README.md)） |
| チームの BT から呼ぶスキル `sleep_motion` | 2026-12-19 に追加。チームの木で、ロボット無しの模擬で「眠る → 起こす」「眠気モーションの途中で紙を置く」が通った（[robodesign2026_jubilant の評価の記録](https://github.com/2026-robodesign-jubilant/robodesign2026_jubilant/blob/main/docs/integration/full_flow_evaluation.md)） |
| LED の明るさをマイコンへ送る | 2026-12-07 にマイコンの実物で確認。チームの launch（`full.launch.py`）では、まだ有効にしていない |

関連するリポジトリ：チーム全体の動かし方は [robodesign2026_jubilant](https://github.com/2026-robodesign-jubilant/robodesign2026_jubilant)、
ライトの回路とマイコンは [micon_for_light](https://github.com/2026-robodesign-jubilant/micon_for_light)、先端の固定パーツは [hardware](https://github.com/2026-robodesign-jubilant/hardware)。

## 構成

| パス | 内容 | ライセンス |
|---|---|---|
| `src/arm_control/` | ROS 2 パッケージ `arm_control`。自作の活動度・眠気・睡眠表現ノード、launch、テスト、資料 | BSD 3-Clause（ルートの `LICENSE`）。公式の launch を元にした `launch/hardware_control.launch.py` と `launch/gazebo_with_table.launch.py` だけ Apache License 2.0 |
| `src/crane_x7_ros/` | [rt-net/crane_x7_ros](https://github.com/rt-net/crane_x7_ros) の Git サブモジュール（公式のまま。書き換えない） | Apache License 2.0（サブモジュール内の `LICENSE`） |
| `src/crane_x7_description/` | **同梱しない**。`crane_x7.repos` で [rt-net/crane_x7_description](https://github.com/rt-net/crane_x7_description) を取得 | RT Corporation 非商用使用許諾規約 |

固定コミットと、公式の launch を元にした自作 launch は [src/arm_control/THIRD_PARTY.md](src/arm_control/THIRD_PARTY.md) にあります。
ほかのモジュールと1つのワークスペースへまとめるときは、パッケージ `arm_control`（`src/arm_control/`）だけを持ち込み、`crane_x7_ros` は統合先のものを使えます。

## セットアップ

Ubuntu 24.04 / ROS 2 Jazzy / Gazebo / MoveIt 2 を使います。

```bash
git clone --recurse-submodules https://github.com/2026-robodesign-jubilant/crane-x7-sleep-model.git ~/crane-x7-sleep-model
cd ~/crane-x7-sleep-model
source /opt/ros/jazzy/setup.bash
```

`--recurse-submodules` で `src/crane_x7_ros/`（サブモジュール）も一緒に取得します。
付けずに clone した場合や、`git pull` のあとに `src/crane_x7_ros/` が空・古い場合は、次を実行します。

```bash
git submodule update --init
```

### サブモジュールになる前のブランチへ切り替えるとき

`src/crane_x7_ros/` をサブモジュールにしたのは 2026-12-14 です。それより前のコミットや古いブランチは、同じ場所に
通常のファイルを持っているので、そのまま `git switch` すると「untracked working tree files would be overwritten」で止まります。
先にサブモジュールの中身を片付けてから切り替えます。

```bash
git submodule deinit -f src/crane_x7_ros
git switch <古いブランチ>
```

新しいブランチへ戻ったら、もう一度取得します。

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

## 起動（シミュレーション）

```bash
ros2 launch arm_control manual_activity.launch.py
```

Gazebo・RViz・グラフが起動し、約 30 秒でうとうと、約 63 秒で眠ります。眠ったら別の端末で手振りの代わりを送ります。

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=87 && ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}"
```

2〜3 秒で Ctrl+C を押すと、起きて元の姿勢へ戻ります。詳細・実機の手順・テストは
[src/arm_control/README.md](src/arm_control/README.md) を参照してください。

## テスト（画面を起動しない）

```bash
python3 src/arm_control/simulation/test_drowsiness.py
python3 src/arm_control/simulation/test_sleep_expression.py
```
