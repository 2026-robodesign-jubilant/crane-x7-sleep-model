#!/usr/bin/env python3
"""/led_brightness（0〜1）をマイコン（STM32）へシリアルで送るROS 2ノード。

送る形式は1行のテキスト `PWMのデューティ（0〜1000の整数）\n`、115200 bps。
受け取るたび（led_node は50 Hz）に1行送る。マイコン側は別の担当で、届いた値をPWMにしてもらう。
形式とマイコンへのお願い（1秒届かなければゆっくり消す等）は LED_SERIAL.md（マイコン担当とは未合意の案）。

人の目は暗いところの差に敏感なので、明るさをそのままデューティにすると暗い光り方の差が見えにくい。
`duty = 明るさ ** gamma`（既定2.2）に直して送る。gamma は実行中に変えられる。
"""

import math
import os
from pathlib import Path

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

DUTY_MAX = 1000
# CRANE-X7 の U2D2（FTDI FT232H）。アームの通信線に書き込まないよう、この機器は開かない。
FORBIDDEN_USB_IDS = {('0403', '6014'): 'U2D2 (CRANE-X7 arm)'}


def brightness_to_line(brightness, gamma):
    """明るさ（0〜1）を送る1行（bytes）にする。"""
    level = min(max(brightness, 0.0), 1.0)
    return f'{round(DUTY_MAX * level ** gamma)}\n'.encode('ascii')


def usb_ids(port, sys_root='/sys/class/tty'):
    """シリアルポートの USB の (vendor, product) を返す。USB でなければ None。"""
    name = os.path.basename(os.path.realpath(port))
    device = Path(sys_root) / name / 'device'
    if not device.exists():
        return None
    path = device.resolve()
    for candidate in (path, *path.parents):
        vendor, product = candidate / 'idVendor', candidate / 'idProduct'
        if vendor.exists() and product.exists():
            return vendor.read_text().strip(), product.read_text().strip()
    return None


def forbidden_reason(port, sys_root='/sys/class/tty'):
    ids = usb_ids(port, sys_root)
    return FORBIDDEN_USB_IDS.get(ids) if ids else None


class LedSerialNode(Node):
    def __init__(self, serial_module=None):
        super().__init__('led_serial_node')
        if serial_module is None:
            import serial as serial_module
        self.serial_module = serial_module
        read_only = ParameterDescriptor(description='起動時に設定する。', read_only=True)
        self.declare_parameter('port', '/dev/ttyACM0', read_only)
        self.declare_parameter('baudrate', 115200, read_only)
        self.declare_parameter('gamma', 2.2, ParameterDescriptor(
            description='duty = 明るさ ** gamma。実行中に変えられる。'))
        self.declare_parameter('retry_period', 2.0, read_only)
        result = self.validate(self.get_parameters(['gamma', 'retry_period']))
        if not result.successful:
            raise ValueError(result.reason)
        self.add_on_set_parameters_callback(self.validate)

        self.port = self.get_parameter('port').value
        reason = forbidden_reason(self.port)
        if reason:
            raise RuntimeError(f'{self.port} is the {reason}; refusing to open it for the LED')
        self.serial = None
        self.sent = 0
        self.open_port()
        self.create_subscription(Float32, '/led_brightness', self.on_brightness, 10)
        self.create_timer(self.get_parameter('retry_period').value, self.retry)
        self.create_timer(5.0, self.report)

    @staticmethod
    def validate(parameters):
        for parameter in parameters:
            if parameter.name in ('gamma', 'retry_period'):
                value = parameter.value
                if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.0:
                    return SetParametersResult(successful=False,
                                               reason=f'{parameter.name} must be positive')
        return SetParametersResult(successful=True)

    def open_port(self):
        try:
            self.serial = self.serial_module.Serial(
                self.port, self.get_parameter('baudrate').value, timeout=0, write_timeout=0.05)
            self.get_logger().info(f'Sending LED duty to {self.port}')
        except (self.serial_module.SerialException, OSError) as error:
            self.serial = None
            self.get_logger().warning(f'Cannot open {self.port}: {error}; retrying',
                                      throttle_duration_sec=10.0)

    def retry(self):
        if self.serial is None:
            self.open_port()

    def on_brightness(self, msg):
        if self.serial is None or not math.isfinite(msg.data):
            return
        try:
            self.serial.write(brightness_to_line(msg.data, self.get_parameter('gamma').value))
            self.sent += 1
        except (self.serial_module.SerialException, OSError) as error:
            # ケーブルが抜けたなど。閉じて、retry で開き直す。マイコンは届かなくなると自分で消す。
            self.get_logger().warning(f'Lost {self.port}: {error}')
            self.close()

    def report(self):
        if self.serial is not None:
            self.get_logger().info(f'{self.sent} lines sent in 5 s', throttle_duration_sec=30.0)
        self.sent = 0

    def close(self):
        if self.serial is not None:
            try:
                self.serial.close()
            except (self.serial_module.SerialException, OSError):
                pass
            self.serial = None


def main():
    rclpy.init()
    node = LedSerialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
