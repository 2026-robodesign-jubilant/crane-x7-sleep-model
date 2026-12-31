"""カメラの画像で手振り→/wake→眠気を試す。アーム・ドライバ・MoveIt は起動しない。

画像の入口は camera:= で選ぶ。
  camera:=webcam（既定）  webcam_publisher（システムの Python）が /dev/videoN を開く → /webcam/image_raw
  camera:=realsense       realsense2_camera（ROS 2 の公式ノード）→ /camera/camera/color/image_raw（カラーだけ。深度は止める）
  camera:=external        カメラのノードは起動しない。ほかで動いているカメラの画像（image_topic:=）を受け取るだけ
width の既定は auto で、webcam は 320、realsense は 424 になる。RealSense の入口は wave_realsense.launch.py。

  wave_wake_node（MediaPipe の venv）→ /wake、/wave/waving、/wave/debug_image
  drowsiness_node（システムの Python）→ /drowsiness、/sleep_state
  rqt_image_view（view:=true のとき）で /wave/debug_image を表示

ROS_DOMAIN_ID は起動した端末の設定をそのまま使う。

実機やシミュレーションの launch と一緒に使うときは drowsiness:=false を付ける（眠気ノードはそちらで動いているので、
2つにしない）。camera:=realsense では device は使わない（/dev/video の番号を調べなくてよい）。
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

REALSENSE_IMAGE = '/camera/camera/color/image_raw'
WEBCAM_IMAGE = '/webcam/image_raw'
AUTO_WIDTH = {'webcam': 320, 'realsense': 424}


def camera_is(name):
    """camera:= が name のときだけ動かす、という条件。"""
    return IfCondition(PythonExpression(["'", LaunchConfiguration('camera'), "' == '", name, "'"]))


def image_topic():
    """手振りノードが受け取るトピック。image_topic:= があればそれ、なければ camera:= から決める。"""
    given, camera = LaunchConfiguration('image_topic'), LaunchConfiguration('camera')
    return PythonExpression(["'", given, "' or ('", WEBCAM_IMAGE, "' if '", camera, "' == 'webcam' else '",
                             REALSENSE_IMAGE, "')"])


def width():
    """幅。auto ならカメラごとの値（1枚が 0.5 MB を超えない大きさ）。"""
    given, camera = LaunchConfiguration('width'), LaunchConfiguration('camera')
    return PythonExpression([str(AUTO_WIDTH), ".get('", camera, "', 0) if '", given, "' == 'auto' else int('", given, "')"])


def fps(kind):
    """コマ数/秒。webcam_publisher の fps は小数、RealSense の指定は整数で渡す。"""
    return PythonExpression([kind, "(float('", LaunchConfiguration('fps'), "'))"])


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
        DeclareLaunchArgument('camera', default_value='webcam', choices=['webcam', 'realsense', 'external'],
                              description='画像の入口。realsense は realsense2_camera を起動する。'
                                          'external はカメラを起動せず image_topic を受け取るだけ'),
        DeclareLaunchArgument('image_topic', default_value='',
                              description=f'受け取る画像のトピック。空なら camera で決まる（external は {REALSENSE_IMAGE}）'),
        DeclareLaunchArgument('device', default_value='0', description='/dev/videoN の N（camera:=webcam のとき）'),
        DeclareLaunchArgument('width', default_value='auto',
                              description='幅。auto は webcam 320・realsense 424。'
                                          '640×480 だと1枚0.92 MBで、届くコマ数が約7コマ/秒に落ちる'),
        DeclareLaunchArgument('height', default_value='240'),
        DeclareLaunchArgument('fps', default_value='30', description='コマ数/秒'),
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
            '-p', ['width:=', width()],
            '-p', ['height:=', LaunchConfiguration('height')],
            '-p', ['fps:=', fps('float')],
        ], condition=camera_is('webcam'), output='screen'),
        # カラーだけを出す。深度・赤外・点群は使わないので止める（USB の帯域と PC の負荷を減らす）。
        # 名前空間と名前は公式の rs_launch.py と同じ camera/camera にして、トピック名を公式の例とそろえる。
        Node(package='realsense2_camera', executable='realsense2_camera_node',
             namespace='camera', name='camera', condition=camera_is('realsense'), output='screen',
             parameters=[{
                 'enable_color': True, 'enable_depth': False,
                 'enable_infra1': False, 'enable_infra2': False,
                 'enable_gyro': False, 'enable_accel': False, 'pointcloud.enable': False,
                 'rgb_camera.color_format': 'RGB8',
                 'rgb_camera.color_profile': ParameterValue(
                     [width(), ',', LaunchConfiguration('height'), ',', fps('int')], value_type=str),
             }]),
        ExecuteProcess(cmd=[
            LaunchConfiguration('mediapipe_python'), str(scripts / 'wave_wake_node.py'), '--ros-args',
            '-r', ['image:=', image_topic()], '-p', ['model_path:=', LaunchConfiguration('model_path')],
        ], output='screen'),
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(scripts / 'drowsiness_node.py'), '--ros-args',
            '-p', ['k_up:=', LaunchConfiguration('k_up')],
        ], condition=IfCondition(LaunchConfiguration('drowsiness')), output='screen'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/wave/debug_image'],
                       condition=IfCondition(LaunchConfiguration('view')), output='screen'),
    ])
