"""RealSense のカラー画像（realsense2_camera 経由）で手振り→/wake を出す。アームは動かさない。

wave_webcam.launch.py を camera:=realsense で起動するだけの入口（424×240・30コマ/秒）。
/dev/video の番号を調べる必要はない。k_up・view・drowsiness・fps などの引数はそのまま使える。
実機やシミュレーションの launch と一緒に使うときは drowsiness:=false を付ける。

ほかのモジュールがすでに realsense2_camera を動かしているときは camera:=external を付ける
（カメラのノードを2つにしない。受け取るトピックは image_topic:= で変えられる）。
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='realsense', choices=['realsense', 'external'],
                              description='external は、すでに動いている RealSense のノードの画像を受け取るだけ'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).resolve().parent / 'wave_webcam.launch.py')),
            launch_arguments={'camera': LaunchConfiguration('camera')}.items()),
    ])
