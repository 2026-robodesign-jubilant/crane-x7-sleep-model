"""チームの BT と一緒に使う入口。ロボット・MoveIt・カメラは起動しない（チームの launch が起動する）。

アームを動かさないノードは、起動したら動き続ける:
  activity_monitor・drowsiness_node（/drowsiness・/sleep_state）・led_node（と led_port:= があれば led_serial_node）
  wave:=true なら手振り（wave_webcam.launch.py を camera:=external で。すでに動いている D435 の画像を受け取るだけ）
アームを動かすのは sleep_motion_server（BT のスキル sleep_motion）だけで、BT に呼ばれている間だけ動く。
sleep_expression・hardware_sleep_expression（/sleep_state で自動で動く）は起動しない。同時に起動しないこと。

例（実機。チームの robot.launch.py を起動したあと）:
  ros2 launch arm_control sleep_model.launch.py camera_model_confirmed:=true
例（モックの腕で試す）:
  ros2 launch arm_control sleep_model.launch.py wave:=false \\
    hardware_plugin:=mock_components/GenericSystem camera_model_confirmed:=true
"""

from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    # ビルドで lib/arm_control に入ったスクリプトを起動する。
    scripts = Path(get_package_prefix('arm_control')) / 'lib' / 'arm_control'
    sim_time = ['use_sim_time:=', LaunchConfiguration('use_sim_time')]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('k_up', default_value='0.03', description='眠くなる速さ（drowsiness_node）'),
        DeclareLaunchArgument('led_port', default_value='',
                              description='STM32 のシリアル（例 /dev/ttyACM0）。空なら送らない。'),
        DeclareLaunchArgument('wave', default_value='true', choices=['true', 'false'],
                              description='手振りで起こす（MediaPipe の venv と手のモデルが要る）'),
        DeclareLaunchArgument('wave_camera', default_value='external',
                              choices=['webcam', 'realsense', 'external'],
                              description='手振りの画像の入口（wave_webcam.launch.py の camera）'),
        DeclareLaunchArgument('wave_image_topic', default_value='/camera/color/image_raw',
                              description='手振りで受け取る画像（チームの D435 のカラー）'),
        DeclareLaunchArgument('sleep_motion', default_value='true', choices=['true', 'false'],
                              description='BT のスキル sleep_motion（sleep_motion_server）を起動する'),
        DeclareLaunchArgument('camera_model_confirmed', default_value='false', choices=['true', 'false'],
                              description='先端の取り付け物の衝突モデルが実物と合っていると確かめたか（false なら動かない）'),
        DeclareLaunchArgument('hardware_plugin', default_value='crane_x7_hardware/CraneX7Hardware',
                              description='動かす相手の ros2_control のプラグイン。モックの腕なら mock_components/GenericSystem'),
        DeclareLaunchArgument('add_floor', default_value='true', choices=['true', 'false'],
                              description='MoveIt の計画の場面に床を足す（共有の move_group。ほかのスキルと干渉するなら false）'),
        DeclareLaunchArgument('add_tip_boxes', default_value='true', choices=['true', 'false'],
                              description='MoveIt の計画の場面に先端の箱（RealSense・ライト・指）を足す'),
        DeclareLaunchArgument('extra_touch_links', default_value='[camera_link]',
                              description='先端の箱と重なってよいリンク。チームの URDF は D435（camera_link）を持つ'),
        *[ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / script), '--ros-args', '-p', sim_time, *extra,
        ], output='both') for script, extra in (
            ('activity_monitor.py', []),
            ('drowsiness_node.py', ['-p', ['k_up:=', LaunchConfiguration('k_up')]]),
            ('led_node.py', []),
        )],
        # LED はアームを動かさない。U2D2（アームのポート）は led_serial_node が開かない。
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'led_serial_node.py'),
            '--ros-args', '-p', sim_time, '-p', ['port:=', LaunchConfiguration('led_port')],
        ], condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('led_port'), "' != ''"])), output='both'),
        # 眠気ノードは上で起動しているので drowsiness:=false。画面は出さない。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).resolve().parent / 'wave_webcam.launch.py')),
            launch_arguments={
                'camera': LaunchConfiguration('wave_camera'),
                'image_topic': LaunchConfiguration('wave_image_topic'),
                'drowsiness': 'false', 'view': 'false',
            }.items(),
            condition=IfCondition(LaunchConfiguration('wave'))),
        # 速さ・振り幅は hardware_activity.launch.py の hardware_sleep_expression と同じ
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'sleep_motion_server.py'),
            '--ros-args', '-p', sim_time,
            '-p', 'velocity_scaling:=0.03', '-p', 'acceleration_scaling:=0.02',
            '-p', 'amplitude_deg:=3.0', '-p', 'period:=6.0',
            '-p', ['camera_model_confirmed:=', LaunchConfiguration('camera_model_confirmed')],
            '-p', ['hardware_plugin:=', LaunchConfiguration('hardware_plugin')],
            '-p', ['add_floor:=', LaunchConfiguration('add_floor')],
            '-p', ['add_tip_boxes:=', LaunchConfiguration('add_tip_boxes')],
            '-p', ['extra_touch_links:=', LaunchConfiguration('extra_touch_links')],
        ], condition=IfCondition(LaunchConfiguration('sleep_motion')), output='both'),
    ])
