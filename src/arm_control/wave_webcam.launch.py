"""内蔵カメラで手振り→/wake→眠気を試す。アーム・ドライバ・MoveIt は起動しない。

  webcam_publisher（システムの Python）→ /webcam/image_raw
  wave_wake_node（MediaPipe の venv）→ /wake、/wave/waving、/wave/debug_image
  drowsiness_node（システムの Python）→ /drowsiness、/sleep_state
  rqt_image_view（view:=true のとき）で /wave/debug_image を表示

ROS_DOMAIN_ID は起動した端末の設定をそのまま使う。

実機やシミュレーションの launch と一緒に使うときは drowsiness:=false を付ける（眠気ノードはそちらで動いているので、
2つにしない）。RealSense のカラー画像は device:=8 など（番号は機器のつなぎ方で変わる）。幅は 424 になる。
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

REPO = Path(__file__).resolve().parents[2]
VENV_PYTHON = REPO / '.venv-mediapipe' / 'bin' / 'python'


def generate_launch_description():
    scripts = Path(__file__).resolve().parent
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='0', description='/dev/videoN の N'),
        DeclareLaunchArgument('width', default_value='320',
                              description='幅。640×480 だと1枚0.92 MBで、届くコマ数が約7コマ/秒に落ちる'),
        DeclareLaunchArgument('height', default_value='240'),
        DeclareLaunchArgument('k_up', default_value='0.03',
                              description='眠くなる速さ。0.3 だと約6秒で asleep、起こすには3秒以上振る'),
        DeclareLaunchArgument('view', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('drowsiness', default_value='true', choices=['true', 'false'],
                              description='眠気ノードも起動する。実機・シミュレーションの launch と一緒に使うときは false。'),
        LogInfo(msg=f'MediaPipe の Python: {VENV_PYTHON}'),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'webcam_publisher.py'), '--ros-args',
            '-r', '__ns:=/webcam', '-p', ['device:=', LaunchConfiguration('device')],
            '-p', ['width:=', LaunchConfiguration('width')],
            '-p', ['height:=', LaunchConfiguration('height')],
        ], output='screen'),
        ExecuteProcess(cmd=[
            str(VENV_PYTHON), str(scripts / 'wave_wake_node.py'), '--ros-args',
            '-r', 'image:=/webcam/image_raw',
        ], output='screen'),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'drowsiness_node.py'), '--ros-args',
            '-p', ['k_up:=', LaunchConfiguration('k_up')],
        ], condition=IfCondition(LaunchConfiguration('drowsiness')), output='screen'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/wave/debug_image'],
                       condition=IfCondition(LaunchConfiguration('view')), output='screen'),
    ])
