#!/usr/bin/env python3
"""カメラ画像から手振りを見つけ、手振りの間 0.5 秒ごとに /wake（std_msgs/Empty）を出す。

MediaPipe 専用の venv（--system-site-packages で ROS も使う）で動かす。
NumPy は ROS と同じ 1.26.4 のまま使い、cv_bridge は使わずに画像を自分で変換する。

購読: image（sensor_msgs/Image、launch で remap）
配信: /wake（std_msgs/Empty）、/wave/waving（std_msgs/Bool、判定の変化時と1秒ごと）、
      /wave/debug_image（sensor_msgs/Image rgb8、手首の位置と判定を描いた確認用）
"""

import os
from pathlib import Path
import signal
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Empty

from wave_detector import MotionGate, WakePacer, WaveDetector



def default_model():
    """ワークスペースのルートにある models/hand_landmarker.task を探す。

    ビルドの方式でこのファイルの場所が変わる（src/ の下か install/ の下か）ので、決め打ちにしない。
    環境変数 ARM_CONTROL_ROOT があればそこだけを見る。なければ起動したフォルダ、このファイルの上のフォルダの順。
    """
    relative = Path('models') / 'hand_landmarker.task'
    if os.environ.get('ARM_CONTROL_ROOT'):
        return Path(os.environ['ARM_CONTROL_ROOT']) / relative
    roots = [Path.cwd(), *Path(__file__).resolve().parents[1:6]]
    return next((root / relative for root in roots if (root / relative).is_file()), roots[0] / relative)


DEFAULT_MODEL = default_model()
# Fast DDS の共有メモリの上限（既定 0.5 MB）。これを超える画像は届くコマ数が落ちる（2026-11-30 実測）。
LARGE_IMAGE_BYTES = 500_000
CHANNELS = {'rgb8': (3, False), 'bgr8': (3, True), 'rgba8': (4, False), 'bgra8': (4, True)}


def image_to_rgb(height, width, step, encoding, data):
    """sensor_msgs/Image の中身を (高さ, 幅, 3) の RGB 配列にする。cv_bridge の代わり。"""
    if encoding not in CHANNELS:
        raise ValueError(f'対応していない画像形式です: {encoding}')
    channels, reversed_order = CHANNELS[encoding]
    if step < width * channels or len(data) < step * height:
        raise ValueError('画像の大きさと data の長さが合いません')
    rows = np.frombuffer(data, dtype=np.uint8, count=step * height).reshape(height, step)
    pixels = rows[:, :width * channels].reshape(height, width, channels)[:, :, :3]
    if reversed_order:
        pixels = pixels[:, :, ::-1]  # BGR → RGB
    return np.ascontiguousarray(pixels)


class FrameStats:
    """period 秒ごとに、1秒あたりのコマ数と所要時間・遅れをまとめた文を返す（それ以外は None）。"""

    def __init__(self, period=5.0, detail_label=None):
        self.period = period
        self.detail_label = detail_label  # 所要時間のうち、特に知りたい部分の名前
        self.reset(None)

    def reset(self, start):
        self.start, self.count, self.busy, self.delay, self.detail = start, 0, [], [], []

    def add(self, now, busy_ms, delay_ms=None, detail_ms=None):
        if self.start is None:
            self.reset(now)  # 最初のコマは時刻の起点にするだけで、数えない
            return None
        self.count += 1
        self.busy.append(busy_ms)
        if delay_ms is not None:
            self.delay.append(delay_ms)
        if detail_ms is not None:
            self.detail.append(detail_ms)
        elapsed = now - self.start
        if self.period <= 0 or elapsed < self.period:
            return None
        mean = lambda values: sum(values) / len(values)
        text = (f'{self.count / elapsed:.1f} コマ/秒、所要 平均 {mean(self.busy):.1f} ms'
                f'（最大 {max(self.busy):.1f} ms')
        if self.detail:
            text += f'、うち{self.detail_label} 平均 {mean(self.detail):.1f} ms'
        text += '）'
        if self.delay:
            text += f'、カメラからの遅れ 平均 {mean(self.delay):.0f} ms'
        self.reset(now)
        return text


def hand_box(landmarks, width, height, margin=0.3):
    """手の21点を囲む四角（画素、少し広げる）。背景の動きを測るとき、この中の点は使わない。"""
    xs = [p.x * width for p in landmarks]
    ys = [p.y * height for p in landmarks]
    pad_x = (max(xs) - min(xs)) * margin + 10
    pad_y = (max(ys) - min(ys)) * margin + 10
    return (int(max(0, min(xs) - pad_x)), int(max(0, min(ys) - pad_y)),
            int(min(width, max(xs) + pad_x)), int(min(height, max(ys) + pad_y)))


def estimate_camera_motion(previous_gray, gray, exclude=None, min_points=8):
    """前のコマ→今のコマで背景がどう動いたか（2×3 の行列、画素）を返す。測れなければ None。

    背景の模様の点（角）を前のコマで探し、今のコマでどこへ動いたかを追う（オプティカルフロー）。
    手の四角 exclude の中の点は使わない。ずれ・回転・拡大縮小をまとめて求め、外れた点は除く（RANSAC）。
    """
    mask = np.full(previous_gray.shape, 255, np.uint8)
    if exclude is not None:
        x0, y0, x1, y1 = exclude
        mask[y0:y1, x0:x1] = 0
    points = cv2.goodFeaturesToTrack(previous_gray, maxCorners=150, qualityLevel=0.01,
                                     minDistance=8, mask=mask)
    if points is None or len(points) < min_points:
        return None
    moved, status, _ = cv2.calcOpticalFlowPyrLK(previous_gray, gray, points, None,
                                                winSize=(21, 21), maxLevel=3)
    found = status.reshape(-1) == 1
    if found.sum() < min_points:
        return None
    matrix, inliers = cv2.estimateAffinePartial2D(points[found], moved[found],
                                                  method=cv2.RANSAC, ransacReprojThreshold=2.0)
    if matrix is None or inliers is None or inliers.sum() < min_points:
        return None
    return matrix


def to_width_units(matrix, width):
    """画素の行列を、幅を1とした単位の行列にする（回転・拡大はそのまま、ずれだけ幅で割る）。"""
    return [[matrix[0][0], matrix[0][1], matrix[0][2] / width],
            [matrix[1][0], matrix[1][1], matrix[1][2] / width]]


def arm_joint_speed(msg, previous, t):
    """アームの関節の速さ（ノルム、rad/s）。グリッパーは除く。速度がなければ位置の差から求める。

    previous は前回の (時刻, {名前: 位置})。求められなければ None。
    """
    arm = [i for i, name in enumerate(msg.name) if 'gripper' not in name]
    if not arm:
        return None
    if len(msg.velocity) == len(msg.name):
        return float(np.sqrt(sum(msg.velocity[i] ** 2 for i in arm)))
    if previous is None or not len(msg.position) == len(msg.name):
        return None
    dt = t - previous[0]
    if dt <= 0:
        return None
    diffs = [(msg.position[i] - previous[1][msg.name[i]]) / dt
             for i in arm if msg.name[i] in previous[1]]
    return float(np.sqrt(sum(d * d for d in diffs))) if diffs else None


def wrist_point(x, y, width, height):
    """MediaPipe の (x/幅, y/高さ) を、どちらも「画面の幅を 1」とした単位にする。"""
    return (x, y * height / width)


def draw_debug(rgb, wrist, waving, axis=None, paused=False):
    """手首に四角、いちばん大きく揺れている向きに線、画面の上端に判定。

    上端：緑＝手振り、灰＝なし、青＝アームが動いているので数えていない。
    """
    out = rgb.copy()
    height, width = out.shape[:2]
    color = (0, 200, 0) if waving else (255, 200, 0)
    out[:8, :] = (0, 120, 255) if paused else (0, 200, 0) if waving else (120, 120, 120)
    if wrist is not None:
        x = int(min(max(wrist[0], 0.0), 1.0) * (width - 1))
        y = int(min(max(wrist[1], 0.0), 1.0) * (height - 1))
        if axis is not None:
            # 向きの単位は幅にそろえてあるので、画素でも同じ向きになる。
            for step in range(-60, 61):
                px, py = int(round(x + axis[0] * step)), int(round(y + axis[1] * step))
                if 0 <= px < width and 0 <= py < height:
                    out[max(0, py - 1):py + 2, max(0, px - 1):px + 2] = (255, 255, 255)
        out[max(0, y - 6):y + 7, max(0, x - 6):x + 7] = color
    return out


class WaveWakeNode:
    def __init__(self, node):
        self.node = node
        params = [('model_path', str(DEFAULT_MODEL)), ('amplitude', 0.08), ('window', 1.5),
                  ('min_reversals', 2), ('lost_timeout', 0.3), ('wake_interval', 0.5),
                  ('debug_image', True), ('stats_period', 5.0), ('compensate_camera', True),
                  ('motion_threshold', 0.05), ('motion_settle', 0.5)]
        for name, value in params:
            node.declare_parameter(name, value)
        get = lambda name: node.get_parameter(name).value
        self.detector = WaveDetector(get('amplitude'), get('window'), get('min_reversals'),
                                     get('lost_timeout'))
        self.pacer = WakePacer(get('wake_interval'))
        self.landmarker, self.make_image = self.create_landmarker(get('model_path'))
        self.debug = get('debug_image')
        self.stats = FrameStats(get('stats_period'), 'MediaPipe')
        self.compensate = get('compensate_camera')
        self.previous_gray = None
        self.previous_box = None
        self.motion_seen = []    # 背景の動きの大きさ [画素/コマ]（ログ用）
        self.motion_missing = 0  # 背景の動きを測れなかったコマ数（ログ用）
        self.last_ms = -1
        self.waving = False
        self.paused = False
        self.last_state_publish = None
        # アームが動いている間は数えない。関節の速さと、表現ノードの「動作中」を見る。
        self.gate = MotionGate(get('motion_threshold'), get('motion_settle'))
        self.previous_joints = None
        node.create_subscription(JointState, '/joint_states', self.on_joint_states,
                                 qos_profile_sensor_data)
        node.create_subscription(Bool, '/expression_active', self.on_expression, 10)
        self.wake = node.create_publisher(Empty, '/wake', 10)
        self.state = node.create_publisher(Bool, '/wave/waving', 10)
        # 確認用の画像は reliable で出す（rqt_image_view など reliable の受け手にも届くように）。
        self.debug_publisher = node.create_publisher(Image, '/wave/debug_image', 1)
        node.create_subscription(Image, 'image', self.on_image, qos_profile_sensor_data)
        node.get_logger().info('手振りの判定を始めます（いちばん大きく揺れる向きで、切り返しが1.5秒に2回で手振り）')

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_joint_states(self, msg):
        t = self.now()
        speed = arm_joint_speed(msg, self.previous_joints, t)
        self.previous_joints = (t, dict(zip(msg.name, msg.position)))
        if speed is not None:
            self.gate.joint_speed(t, speed)

    def on_expression(self, msg):
        self.gate.expression(self.now(), msg.data)

    @staticmethod
    def create_landmarker(model_path):
        import mediapipe as mp  # venv にだけ入っている。テストではこのノードを作らない
        from mediapipe.tasks import python as mp_tasks
        from mediapipe.tasks.python import vision
        if not Path(model_path).is_file():
            raise FileNotFoundError(
                f'手のモデルがありません: {model_path}（model_path か環境変数 ARM_CONTROL_ROOT で場所を指定できます）')
        options = vision.HandLandmarkerOptions(
            base_options=mp_tasks.BaseOptions(model_asset_path=str(model_path)),
            running_mode=vision.RunningMode.VIDEO, num_hands=1)
        landmarker = vision.HandLandmarker.create_from_options(options)
        return landmarker, lambda rgb: mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

    def on_image(self, msg):
        started = time.perf_counter()
        try:
            rgb = image_to_rgb(msg.height, msg.width, msg.step, msg.encoding, msg.data)
        except ValueError as error:
            self.node.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return
        if len(msg.data) > LARGE_IMAGE_BYTES:
            self.node.get_logger().warning(
                f'画像が {msg.width}×{msg.height}（{len(msg.data) / 1e6:.2f} MB）です。0.5 MB を超えると届くコマ数が大きく減り、'
                '手振りを数えにくくなります。カメラの大きさの指定を確認してください', throttle_duration_sec=10.0)
        now = self.node.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        delay_ms = (now - stamp) / 1e6 if stamp > 0 else None
        t = now * 1e-9
        ms = max(now // 1_000_000, self.last_ms + 1)  # MediaPipe は時刻が増え続ける必要がある
        self.last_ms = ms
        mp_started = time.perf_counter()
        result = self.landmarker.detect_for_video(self.make_image(rgb), ms)
        mp_ms = (time.perf_counter() - mp_started) * 1000
        wrist = None
        box = None
        if result.hand_landmarks:
            point = result.hand_landmarks[0][0]  # 0番が手首
            wrist = (point.x, point.y)
            box = hand_box(result.hand_landmarks[0], msg.width, msg.height)
        if self.compensate:
            self.correct_camera_motion(rgb, box, msg.width)
        point = None if wrist is None else wrist_point(*wrist, msg.width, msg.height)
        paused = self.gate.blocked(t)
        if paused != self.paused:
            self.node.get_logger().info('アームが動いているので、手振りを数えません' if paused
                                        else 'アームが止まったので、手振りを数え直します')
        self.paused = paused
        if paused:
            self.detector.reset()  # 動いている間の位置は使わない
            waving = False
        else:
            waving = self.detector.update(t, point)
        if waving != self.waving:
            self.node.get_logger().info('手振りを検出しました' if waving else '手振りが終わりました')
        if (waving != self.waving or self.last_state_publish is None
                or t - self.last_state_publish >= 1.0):
            self.state.publish(Bool(data=waving))
            self.last_state_publish = t
        self.waving = waving
        if self.pacer.tick(t, waving):
            self.wake.publish(Empty())
        if self.debug and self.debug_publisher.get_subscription_count() > 0:
            out = draw_debug(rgb, wrist, waving,
                             self.detector.axis if wrist is not None and not paused else None, paused)
            image = Image(header=msg.header, height=out.shape[0], width=out.shape[1],
                          encoding='rgb8', step=out.shape[1] * 3)
            image.data = out.tobytes()
            self.debug_publisher.publish(image)
        summary = self.stats.add(time.monotonic(), (time.perf_counter() - started) * 1000,
                                 delay_ms, mp_ms)
        if summary:
            if self.compensate:
                measured = len(self.motion_seen)
                mean = sum(self.motion_seen) / measured if measured else 0.0
                summary += (f'、背景の動き 平均 {mean:.1f} 画素/コマ'
                            f'（測れなかったコマ {self.motion_missing}）')
                self.motion_seen, self.motion_missing = [], 0
            self.node.get_logger().info('判定: ' + summary)

    def correct_camera_motion(self, rgb, box, width):
        """背景の動きを測り、手振りの判定に残っている過去の位置を今のコマの見え方に直す。"""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        previous, previous_box = self.previous_gray, self.previous_box
        self.previous_gray, self.previous_box = gray, box
        if previous is None or previous.shape != gray.shape:
            return
        # 前のコマで手があった場所を除く。前のコマで手がなければ、今の場所を除く。
        matrix = estimate_camera_motion(previous, gray, previous_box or box)
        if matrix is None:
            self.motion_missing += 1  # 模様の少ない背景など。動いていないものとして扱う
            return
        self.motion_seen.append(float(np.hypot(matrix[0][2], matrix[1][2])))
        self.detector.apply_camera_motion(to_width_units(matrix, width))


def spin_until_interrupted(node):
    """Ctrl+C で「止める」印だけを付け、画像の受け取りの途中では止めない。

    普通の KeyboardInterrupt は ROS がメッセージを変換している最中にも割り込み、
    終了時に RuntimeError の表示が出ることがあったため。
    """
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while not stop and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('wave_wake')
    wave = None
    try:
        wave = WaveWakeNode(node)
        spin_until_interrupted(node)
    finally:
        if wave is not None:
            wave.landmarker.close()  # 終了時の後片付けエラーを避けるため、先に閉じる
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
