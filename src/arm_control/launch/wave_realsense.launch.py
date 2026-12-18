"""RealSense のカラー画像（realsense2_camera 経由）で手振り→/wake を出す。アームは動かさない。

wave_webcam.launch.py を camera:=realsense、424×240・30コマ/秒で起動するだけの入口。
/dev/video の番号を調べる必要はない。k_up・view・drowsiness などの引数はそのまま使える。
実機やシミュレーションの launch と一緒に使うときは drowsiness:=false を付ける。
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        # 640×480 は1枚0.92 MBで、届くコマ数が大きく落ちる（wave_webcam.launch.py の width の説明）。
        DeclareLaunchArgument('width', default_value='424'),
        DeclareLaunchArgument('height', default_value='240'),
        DeclareLaunchArgument('fps', default_value='30'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).resolve().parent / 'wave_webcam.launch.py')),
            launch_arguments={
                'camera': 'realsense',
                'width': LaunchConfiguration('width'),
                'height': LaunchConfiguration('height'),
                'fps': LaunchConfiguration('fps'),
            }.items()),
    ])
