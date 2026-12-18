"""Gazebo を使わず、眠気ノード・LEDノード・LEDの画面だけで光り方を見る。

アームがないので活動度は0のまま、眠気は増えるだけ。既定の k_up=0.1 では
約9秒でうとうと、約19秒で眠る（通常の0.03では約30秒・約63秒）。
別端末（ROS_DOMAIN_ID=87）から /wake を送ると起きる。
"""

import atexit
import fcntl
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression

_session_lock = None


def generate_launch_description():
    global _session_lock
    # 手動launchと同じ domain 87 を使うので、同時に動かすと眠気ノードが2つになる。同じロックで防ぐ。
    _session_lock = open('/tmp/crane_x7_manual_activity.lock', 'a')
    try:
        fcntl.flock(_session_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        _session_lock.close()
        _session_lock = None
        return LaunchDescription([
            LogInfo(msg='手動launch（またはこのデモ）が既に起動中です。手動launchにはLEDの画面も含まれます。'),
            EmitEvent(event=Shutdown(reason='Manual simulation already running')),
        ])
    atexit.register(_session_lock.close)
    # ビルドで lib/arm_control に入ったスクリプトを起動する。
    scripts = Path(get_package_prefix('arm_control')) / 'lib' / 'arm_control'
    return LaunchDescription([
        DeclareLaunchArgument('k_up', default_value='0.1',
                              description='眠くなる速さ。通常は0.03（約30秒でうとうと）。'),
        DeclareLaunchArgument('led_port', default_value='',
                              description='STM32 のシリアル（例 /dev/ttyACM0）。空なら送らない。'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '87'),
        SetEnvironmentVariable('ROS_HOME', '/tmp/crane_x7_manual_ros'),
        SetEnvironmentVariable('ROS_LOG_DIR', '/tmp/crane_x7_manual_ros/log'),
        LogInfo(msg='LEDデモ：アームなし。別端末で export ROS_DOMAIN_ID=87 のあと '
                    'ros2 topic pub -r 2 /wake std_msgs/msg/Empty "{}" で起こせます。'),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'drowsiness_node.py'),
            '--ros-args', '-p', ['k_up:=', LaunchConfiguration('k_up')],
        ], output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3', str(scripts / 'led_node.py')], output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3', str(scripts / 'led_viewer.py')],
                       output='screen'),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'led_serial_node.py'),
            '--ros-args', '-p', ['port:=', LaunchConfiguration('led_port')],
        ], condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('led_port'), "' != ''"])), output='screen'),
    ])
