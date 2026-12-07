"""led_serial_node の送る形式・U2D2 を開かない確認・送信と再接続を、本物のシリアルなしで確かめる。"""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Float32

from led_serial_node import LedSerialNode, brightness_to_line, forbidden_reason, usb_ids


def fake_sys_tty(root, name, vendor, product):
    """/sys/class/tty/<name>/device → USB 機器のフォルダ（idVendor・idProduct あり）を作る。"""
    usb = Path(root) / 'devices' / 'usb1' / '1-1'
    interface = usb / '1-1:1.0'
    interface.mkdir(parents=True)
    (usb / 'idVendor').write_text(vendor + '\n')
    (usb / 'idProduct').write_text(product + '\n')
    tty = Path(root) / 'class' / 'tty' / name
    tty.mkdir(parents=True)
    (tty / 'device').symlink_to(interface)
    return str(Path(root) / 'class' / 'tty')


class LineFormatTest(unittest.TestCase):
    def test_gamma_and_range(self):
        self.assertEqual(brightness_to_line(1.0, 2.2), b'1000\n')
        self.assertEqual(brightness_to_line(0.0, 2.2), b'0\n')
        self.assertEqual(brightness_to_line(0.5, 1.0), b'500\n')
        self.assertEqual(brightness_to_line(0.5, 2.2), b'218\n')   # 0.5^2.2 = 0.2176
        self.assertEqual(brightness_to_line(0.05, 2.2), b'1\n')    # 呼吸のいちばん暗いところ
        self.assertEqual(brightness_to_line(0.4, 2.2), b'133\n')   # 呼吸のいちばん明るいところ
        self.assertEqual(brightness_to_line(1.7, 2.2), b'1000\n')
        self.assertEqual(brightness_to_line(-0.2, 2.2), b'0\n')


class PortGuardTest(unittest.TestCase):
    def test_refuses_u2d2(self):
        with tempfile.TemporaryDirectory() as root:
            sys_root = fake_sys_tty(root, 'ttyUSB0', '0403', '6014')
            self.assertEqual(usb_ids('/dev/ttyUSB0', sys_root), ('0403', '6014'))
            self.assertIn('U2D2', forbidden_reason('/dev/ttyUSB0', sys_root))

    def test_allows_st_link(self):
        with tempfile.TemporaryDirectory() as root:
            sys_root = fake_sys_tty(root, 'ttyACM0', '0483', '374b')
            self.assertIsNone(forbidden_reason('/dev/ttyACM0', sys_root))

    def test_missing_port_is_not_forbidden(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertIsNone(usb_ids('/dev/ttyACM9', root))


class FakeSerialModule:
    class SerialException(Exception):
        pass

    def __init__(self):
        self.fail_open = False
        self.opened = []

    def Serial(self, port, baudrate, **kwargs):
        if self.fail_open:
            raise self.SerialException('no device')
        port_obj = FakePort(self, port, baudrate)
        self.opened.append(port_obj)
        return port_obj


class FakePort:
    def __init__(self, module, port, baudrate):
        self.module, self.port, self.baudrate = module, port, baudrate
        self.written = []
        self.fail_write = False
        self.closed = False

    def write(self, data):
        if self.fail_write:
            raise self.module.SerialException('unplugged')
        self.written.append(data)

    def close(self):
        self.closed = True


class NodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def make_node(self, serial_module):
        node = LedSerialNode(serial_module=serial_module)
        self.addCleanup(node.destroy_node)
        return node

    def test_sends_one_line_per_message(self):
        module = FakeSerialModule()
        node = self.make_node(module)
        port = module.opened[0]
        self.assertEqual((port.port, port.baudrate), ('/dev/ttyACM0', 115200))
        node.on_brightness(Float32(data=1.0))
        node.on_brightness(Float32(data=float('nan')))  # 送らない
        node.set_parameters([Parameter('gamma', value=1.0)])
        node.on_brightness(Float32(data=0.3))
        self.assertEqual(port.written, [b'1000\n', b'300\n'])

    def test_rejects_bad_gamma(self):
        node = self.make_node(FakeSerialModule())
        result = node.set_parameters([Parameter('gamma', value=0.0)])[0]
        self.assertFalse(result.successful)

    def test_reopens_after_unplug(self):
        module = FakeSerialModule()
        node = self.make_node(module)
        first = module.opened[0]
        first.fail_write = True
        node.on_brightness(Float32(data=0.5))  # 抜けた
        self.assertTrue(first.closed)
        self.assertIsNone(node.serial)
        module.fail_open = True
        node.retry()                            # まだ挿さっていない
        self.assertIsNone(node.serial)
        module.fail_open = False
        node.retry()                            # 挿し直した
        node.on_brightness(Float32(data=1.0))
        self.assertEqual(module.opened[1].written, [b'1000\n'])

    def test_starts_without_device_and_retries(self):
        module = FakeSerialModule()
        module.fail_open = True
        node = self.make_node(module)
        self.assertIsNone(node.serial)
        node.on_brightness(Float32(data=1.0))  # 開いていなければ何もしない
        module.fail_open = False
        node.retry()
        self.assertIsNotNone(node.serial)


if __name__ == '__main__':
    unittest.main()
