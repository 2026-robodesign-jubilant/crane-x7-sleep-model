#!/usr/bin/env bash
# 本番デモ用：実機で確認済みの版（タグ demo-verified-1214、2026-12-14 14:44 に実機で通った版）を起動する。
# 使い方は ./demo.sh だけを打つと出る。手順は DEMO.md。
# 端末ごとの ROS の読み込みと ROS_DOMAIN_ID は、この中で毎回そろえる。

set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${DEMO_WS:-$HERE/../crane-x7-sleep-model-demo}"   # 確認済みの版を取り出したフォルダ
DOMAIN="${DEMO_DOMAIN:-88}"
ARM="$WS/src/arm_control"

say()  { printf '%s\n' "$*"; }
stop() { printf '\n[止めました] %s\n' "$*" >&2; exit 1; }

setup_ros() {
    [ -f "$WS/install/setup.bash" ] || stop "確認済みの版がありません: $WS（作り方は DEMO.md の「作り直す」）"
    # ほかのワークスペースを読み込んだ端末でも、確認済みの版だけを使う。
    unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$WS/install/setup.bash"
    set -u
    export ROS_DOMAIN_ID="$DOMAIN"
    cd "$WS"
}

arm_port() {   # 引数があればそれ。なければ 1 本だけある /dev/ttyUSB* を使う。
    if [ -n "${1:-}" ]; then say "$1"; return; fi
    local ports=(/dev/ttyUSB*)
    [ -e "${ports[0]}" ] || stop "/dev/ttyUSB* がありません。アームの USB を差してください。"
    [ "${#ports[@]}" -eq 1 ] || stop "/dev/ttyUSB* が複数あります（${ports[*]}）。./demo.sh arm /dev/ttyUSB0 のように指定してください。"
    say "${ports[0]}"
}

running() { pgrep -f "$1" >/dev/null; }

realsense_nodes() {   # RealSense の画像の入口（/dev/videoN の N）を、開かずに名前だけで並べる。
    local dir
    for dir in /sys/class/video4linux/video*; do
        [ -e "$dir/name" ] || continue
        grep -qi realsense "$dir/name" && [ "$(cat "$dir/index" 2>/dev/null)" = 0 ] && say "${dir##*video}"
    done | sort -n
}

case "${1:-}" in
arm)    # 端末1：アーム・MoveIt・眠気・表現（表現は止まったまま起動する）
    running 'ros2 launch .*hardware_activity\.launch\.py' && stop "実機の launch がもう動いています。二重に起動すると状態が往復します。"
    running 'gz sim' && stop "Gazebo が動いています。先に止めてください。"
    port="$(arm_port "${2:-}")" || exit 1
    setup_ros
    say "非常停止は解除しましたか？ 腕は深く折りたたまず、肘を開いた姿勢にしてありますか？"
    say "モーターの返事を確かめます（$port）..."
    answer="$(python3 "$ARM/ping_dynamixel.py" "$port" 2>&1)"
    say "$answer"
    grep -q '8/8' <<<"$answer" || stop "モーターが 8 台そろって返事をしません。非常停止ボタン → モーター電源 → コードの順に見てください。"
    exec ros2 launch ./src/arm_control/hardware_activity.launch.py "port:=$port" camera_model_confirmed:=true
    ;;
wave)   # 端末2：RealSense の手振り（眠気ノードは端末1のものを使う）
    running 'ros2 launch .*wave_webcam\.launch\.py' && stop "手振りの launch がもう動いています。"
    device="${2:-8}"
    nodes="$(realsense_nodes | tr '\n' ' ')"
    [ -n "$nodes" ] || stop "RealSense が見つかりません。USB 3 のケーブルで差してください。"
    case " $nodes" in *" $device "*) ;; *)
        stop "/dev/video$device は RealSense ではありません。RealSense は: $nodes（カラーはふつう最後の番号）。./demo.sh wave 番号 で指定してください。" ;;
    esac
    speed="$(cat "$(readlink -f "/sys/class/video4linux/video$device/device")/../speed" 2>/dev/null || true)"
    [ "${speed:-0}" -ge 5000 ] 2>/dev/null \
        || stop "RealSense が USB 2 でつながっています（速さ ${speed:-不明}）。画像が届きません。USB 3 のケーブルと口に替えてください。"
    setup_ros
    exec ros2 launch ./src/arm_control/wave_webcam.launch.py "device:=$device" width:=424 height:=240 drowsiness:=false
    ;;
led)    # 端末（任意）：LED の明るさを STM32 へ送る
    port="${2:-/dev/ttyACM0}"
    [ -e "$port" ] || stop "$port がありません。マイコンの USB を差してください。"
    setup_ros
    exec python3 "$ARM/led_serial_node.py" --ros-args -p "port:=$port"
    ;;
start)  # 端末3：起こしてから表現を開始する（ここで腕が動き出す）
    setup_ros
    count="$(ros2 topic info /sleep_state 2>/dev/null | sed -n 's/^Publisher count: //p')"
    [ "${count:-0}" = 1 ] || stop "/sleep_state を出しているノードが ${count:-0} 個です（1個のはず）。./demo.sh arm が動いているか、二重に起動していないか見てください。"
    say "awake になるまで /wake を送ります..."
    ros2 topic pub -r 2 /wake std_msgs/msg/Empty '{}' >/dev/null &
    pub=$!
    trap 'kill $pub 2>/dev/null' EXIT
    for _ in $(seq 20); do
        state="$(timeout 3 ros2 topic echo --once --field data /sleep_state 2>/dev/null | head -1)"
        [ "$state" = awake ] && break
        sleep 0.5
    done
    kill $pub 2>/dev/null
    [ "${state:-}" = awake ] || stop "awake になりません（今: ${state:-不明}）。開始していません。"
    say "awake。表現を開始します。約30秒でうとうと、約65秒で眠ります。"
    timeout 15 ros2 service call /sleep_expression/enable std_srvs/srv/SetBool '{data: true}' \
        || stop "開始サービスが返事をしません。端末1のログを見てください。"
    ;;
wake)   # 手振りの代わりに起こす（手振りが効かないときの予備）
    setup_ros
    ros2 topic pub -r 2 -t 8 /wake std_msgs/msg/Empty '{}' >/dev/null
    say "/wake を 4 秒送りました。"
    ;;
pause)  # 表現だけ止める（その場で止まる。元の姿勢へは戻らない。トルクは入ったまま）
    setup_ros
    timeout 15 ros2 service call /sleep_expression/enable std_srvs/srv/SetBool '{data: false}'
    ;;
state)  # 今の状態（awake / drowsy / asleep）を見続ける
    setup_ros
    exec ros2 topic echo --field data /sleep_state
    ;;
*)
    cat <<'EOF'
本番デモ（実機で確認済みの版）。端末を 3 つ開いて、上から順に：

  ./demo.sh arm      端末1  アームを起動（トルクが入る。まだ動かない）
  ./demo.sh wave     端末2  RealSense の手振り
  ./demo.sh start    端末3  表現を開始（ここで動き出す）

予備：
  ./demo.sh wake     手振りの代わりに起こす
  ./demo.sh led      LED をマイコンへ送る（別の端末で）
  ./demo.sh state    今の状態を見る
  ./demo.sh pause    表現だけ止める

終わるとき：腕を手で支える → 端末1で Ctrl+C → 支えたまま電源を切る
EOF
    ;;
esac
