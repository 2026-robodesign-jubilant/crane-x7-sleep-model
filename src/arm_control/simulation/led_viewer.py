#!/usr/bin/env python3
"""/led_brightness を受け取り、画面の丸いLEDをその明るさで光らせる確認用ウィンドウ。

LEDの機材が決まるまでの代わり。led_node.py の出力をそのまま見るので、Gazebo と一緒に動作確認できる。
下の帯は直近10秒の明るさ（まばたき・呼吸の形が見える）。
"""

from collections import deque
import signal
import sys
import threading
import time

from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QRadialGradient
from python_qt_binding.QtWidgets import QApplication, QWidget
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32, String

HISTORY_SECONDS = 10.0
STALE_SECONDS = 1.0
OFF = (40, 32, 24)       # 消えているときのLEDの色（暗い茶色）
ON = (255, 196, 110)     # 最大の明るさの色（暖色の白）
STATE_LABELS = {'awake': '起きている', 'drowsy': 'うとうと', 'asleep': '眠る'}


def mix(off, on, ratio):
    return QColor(*(round(a + (b - a) * ratio) for a, b in zip(off, on)))


class LedWidget(QWidget):
    """明るさ（0〜1）・状態・眠気を受け取って描くだけ。ROSに依存しない。"""

    def __init__(self):
        super().__init__()
        self.setWindowTitle('CRANE-X7 LED（/led_brightness）')
        self.resize(420, 520)
        self.brightness = None
        self.state = None
        self.drowsiness = None
        self.age = None
        self.history = deque()  # (時刻, 明るさ)

    def set_values(self, brightness, state, drowsiness, age, now):
        self.brightness, self.state, self.drowsiness, self.age = brightness, state, drowsiness, age
        if brightness is not None and (age is None or age <= STALE_SECONDS):
            self.history.append((now, brightness))
        while self.history and now - self.history[0][0] > HISTORY_SECONDS:
            self.history.popleft()
        self.now = now
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        width, height = self.width(), self.height()
        painter.fillRect(self.rect(), QColor(12, 12, 16))
        level = self.brightness if self.brightness is not None else 0.0
        stale = self.brightness is None or (self.age is not None and self.age > STALE_SECONDS)

        # LED本体と周りのにじみ。明るいほどにじみが大きく濃い。
        center = QPointF(width / 2, height * 0.38)
        radius = min(width, height) * 0.16
        glow = QRadialGradient(center, radius * 3.2)
        glow.setColorAt(0.0, QColor(*ON, round(170 * level)))
        glow.setColorAt(0.35, QColor(*ON, round(60 * level)))
        glow.setColorAt(1.0, QColor(*ON, 0))
        painter.setPen(Qt.NoPen)
        painter.setBrush(glow)
        painter.drawEllipse(center, radius * 3.2, radius * 3.2)
        body = QRadialGradient(center, radius)
        body.setColorAt(0.0, mix(OFF, (255, 240, 215), level))
        body.setColorAt(1.0, mix(OFF, ON, level))
        painter.setBrush(body)
        painter.setPen(QPen(QColor(90, 80, 70), 2))
        painter.drawEllipse(center, radius, radius)

        # 数値
        painter.setPen(QColor(220, 220, 220))
        font = QFont()
        font.setPointSize(13)
        painter.setFont(font)
        if self.brightness is None:
            lines = ['/led_brightness を待っています']
        else:
            state = STATE_LABELS.get(self.state, '不明') if self.state else '不明'
            sleepiness = '—' if self.drowsiness is None else f'{self.drowsiness:.2f}'
            lines = [f'明るさ {level:.2f}', f'状態 {state}（{self.state or "?"}）  眠気 {sleepiness}']
            if stale:
                lines.append(f'{self.age:.1f}秒 新しい値が届いていません')
        text_top = height * 0.66
        for i, line in enumerate(lines):
            painter.drawText(QRectF(0, text_top + i * 26, width, 26), Qt.AlignCenter, line)

        # 直近10秒の明るさの帯
        margin = 24
        box = QRectF(margin, height - 88, width - 2 * margin, 64)
        painter.setPen(QPen(QColor(70, 70, 80), 1))
        painter.setBrush(QColor(22, 22, 28))
        painter.drawRect(box)
        painter.setPen(QColor(140, 140, 150))
        font.setPointSize(9)
        painter.setFont(font)
        painter.drawText(QRectF(box.left(), box.top() - 18, box.width(), 16),
                         Qt.AlignLeft, '直近10秒の明るさ')
        if len(self.history) >= 2:
            path = QPainterPath()
            for i, (t, value) in enumerate(self.history):
                x = box.right() - (self.now - t) / HISTORY_SECONDS * box.width()
                y = box.bottom() - value * box.height()
                if i == 0:
                    path.moveTo(x, y)
                else:
                    path.lineTo(x, y)
            painter.setPen(QPen(QColor(*ON), 2))
            painter.setBrush(Qt.NoBrush)
            painter.drawPath(path)
        painter.end()


def main():
    app = QApplication(sys.argv)
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    node = Node('led_viewer')
    latest = {'brightness': None, 'state': None, 'drowsiness': None, 'received': None}
    lock = threading.Lock()

    def on_brightness(msg):
        with lock:
            latest.update(brightness=msg.data, received=time.monotonic())

    def on_state(msg):
        with lock:
            latest['state'] = msg.data

    def on_drowsiness(msg):
        with lock:
            latest['drowsiness'] = msg.data

    node.create_subscription(Float32, '/led_brightness', on_brightness, 10)
    node.create_subscription(String, '/sleep_state', on_state, 10)
    node.create_subscription(Float32, '/drowsiness', on_drowsiness, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    worker = threading.Thread(target=spin, daemon=True)
    worker.start()
    widget = LedWidget()

    def refresh():
        now = time.monotonic()
        with lock:
            values = dict(latest)
        age = None if values['received'] is None else now - values['received']
        widget.set_values(values['brightness'], values['state'], values['drowsiness'], age, now)

    timer = QTimer(widget)
    timer.timeout.connect(refresh)
    timer.start(16)  # 約60コマ/秒で描き直す（led_node は50 Hz）
    widget.show()
    try:
        app.exec_()
    finally:
        timer.stop()
        executor.shutdown()
        worker.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
