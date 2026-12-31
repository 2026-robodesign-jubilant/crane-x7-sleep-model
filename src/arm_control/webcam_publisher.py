#!/usr/bin/env python3
"""ノートPCの内蔵カメラ（V4L2）の画像を sensor_msgs/Image（bgr8）で配信する。

システムの Python（apt の OpenCV）で動かす。MediaPipe の venv は使わない。
手振り判定を RealSense なしで試すための入口。RealSense では realsense2_camera の画像を使う。
"""

import time

import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

from wave_wake_node import FrameStats, spin_until_interrupted


class WebcamPublisher:
    def __init__(self, node):
        self.node = node
        # 既定は 320×240。640×480（1枚0.92 MB）は Fast DDS の共有メモリの上限（既定0.5 MB）を超えて
        # 別の経路で分割して送られ、受け手に届くのが約7コマ/秒に落ちた（2026-11-30 実測）。
        for name, value in [('device', 0), ('width', 320), ('height', 240), ('fps', 30.0)]:
            node.declare_parameter(name, value)
        device = node.get_parameter('device').value
        self.capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            raise RuntimeError(f'/dev/video{device} を開けませんでした')
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, node.get_parameter('width').value)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, node.get_parameter('height').value)
        self.publisher = node.create_publisher(Image, 'image_raw', qos_profile_sensor_data)
        self.failures = 0
        self.stats = FrameStats(5.0, '配信')
        node.create_timer(1.0 / node.get_parameter('fps').value, self.capture_frame)
        fourcc = int(self.capture.get(cv2.CAP_PROP_FOURCC))
        size = (self.capture.get(cv2.CAP_PROP_FRAME_WIDTH) * self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT) * 3)
        if size > 500_000:
            node.get_logger().warning(
                f'1枚 {size / 1e6:.2f} MB です。0.5 MB を超えると受け手に届くコマ数が大きく減ります')
        node.get_logger().info(
            f'/dev/video{device} の画像を配信します（'
            f'{int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT))}、'
            f'{"".join(chr((fourcc >> 8 * i) & 0xFF) for i in range(4))}、'
            f'カメラの申告 {self.capture.get(cv2.CAP_PROP_FPS):.0f} コマ/秒）')

    def capture_frame(self):
        started = time.perf_counter()
        ok, frame = self.capture.read()
        if not ok:
            self.failures += 1
            self.node.get_logger().warning('カメラ画像を読めませんでした', throttle_duration_sec=2.0)
            return
        publish_started = time.perf_counter()
        msg = Image()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'webcam'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.publisher.publish(msg)
        done = time.perf_counter()
        # 所要＝読み取り（カメラの次のコマを待つ時間を含む）＋配信
        summary = self.stats.add(time.monotonic(), (done - started) * 1000,
                                 detail_ms=(done - publish_started) * 1000)
        if summary:
            self.node.get_logger().info('カメラ: ' + summary)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('webcam_publisher')
    camera = None
    try:
        camera = WebcamPublisher(node)
        spin_until_interrupted(node)
    finally:
        if camera is not None:
            camera.capture.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
