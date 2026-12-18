"""内蔵カメラで手振り→/wake→眠気を試す。アーム・ドライバ・MoveIt は起動しない。

  webcam_publisher（システムの Python）→ /webcam/image_raw
  wave_wake_node（MediaPipe の venv）→ /wake、/wave/waving、/wave/debug_image
  drowsiness_node（システムの Python）→ /drowsiness、/sleep_state
  rqt_image_view（view:=true のとき）で /wave/debug_image を表示

ROS_DOMAIN_ID は起動した端末の設定をそのまま使う。

実機やシミュレーションの launch と一緒に使うときは drowsiness:=false を付ける（眠気ノードはそちらで動いているので、
2つにしない）。RealSense のカラー画像は device:=8 など（番号は機器のつなぎ方で変わる）。幅は 424 になる。
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def find_in_workspace(relative):
    """ワークスペースのルートにある venv やモデルを探す。

    ビルド後はこの launch が install/ の下に入るので、自分の場所からは決められない。
    環境変数 ARM_CONTROL_ROOT があればそこだけを見る。
    なければ起動したフォルダ、--symlink-install の元フォルダ、install/ の親の順に探す。
    """
    if os.environ.get('ARM_CONTROL_ROOT'):
        return Path(os.environ['ARM_CONTROL_ROOT']) / relative
    roots = [Path.cwd(), *Path(__file__).resolve().parents[2:6]]
    return next((root / relative for root in roots if (root / relative).exists()), roots[0] / relative)


def check_files(context):
    """無いものを起動しようとして分かりにくく落ちる前に、何が無いかを伝える。"""
    for name, what in (('mediapipe_python', 'MediaPipe を入れた venv の python'), ('model_path', '手のモデル')):
        path = LaunchConfiguration(name).perform(context)
        if not Path(path).is_file():
            raise RuntimeError(
                f'{what}がありません: {path}\n'
                f'ワークスペースのルートで起動するか、環境変数 ARM_CONTROL_ROOT か {name}:= で場所を指定してください。'
                '作り方は src/arm_control/README.md の手振りの節にあります。何も起動していません。')
    return []


def generate_launch_description():
    # ビルドで lib/arm_control に入ったスクリプトを起動する。
    scripts = Path(get_package_prefix('arm_control')) / 'lib' / 'arm_control'
    venv_python = find_in_workspace('.venv-mediapipe/bin/python')
    model = find_in_workspace('models/hand_landmarker.task')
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
        DeclareLaunchArgument('mediapipe_python', default_value=str(venv_python),
                              description='MediaPipe を入れた venv の python'),
        DeclareLaunchArgument('model_path', default_value=str(model),
                              description='手のモデル hand_landmarker.task の場所'),
        OpaqueFunction(function=check_files),
        LogInfo(msg=['MediaPipe の Python: ', LaunchConfiguration('mediapipe_python')]),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'webcam_publisher.py'), '--ros-args',
            '-r', '__ns:=/webcam', '-p', ['device:=', LaunchConfiguration('device')],
            '-p', ['width:=', LaunchConfiguration('width')],
            '-p', ['height:=', LaunchConfiguration('height')],
        ], output='screen'),
        ExecuteProcess(cmd=[
            LaunchConfiguration('mediapipe_python'), str(scripts / 'wave_wake_node.py'), '--ros-args',
            '-r', 'image:=/webcam/image_raw', '-p', ['model_path:=', LaunchConfiguration('model_path')],
        ], output='screen'),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'drowsiness_node.py'), '--ros-args',
            '-p', ['k_up:=', LaunchConfiguration('k_up')],
        ], condition=IfCondition(LaunchConfiguration('drowsiness')), output='screen'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/wave/debug_image'],
                       condition=IfCondition(LaunchConfiguration('view')), output='screen'),
    ])
