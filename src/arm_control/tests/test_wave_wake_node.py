"""cv_bridge の代わりの画像変換と、確認用画像の描画を確かめる（MediaPipe は使わない）。"""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2

from sensor_msgs.msg import JointState

from wave_wake_node import (FrameStats, arm_joint_speed, draw_debug, estimate_camera_motion, hand_box,
                            image_to_rgb, to_width_units, wrist_point)


class ImageToRgbTest(unittest.TestCase):
    def setUp(self):
        # 2行×3列。画素ごとに (R, G, B) = (10*i, 10*i+1, 10*i+2)
        self.rgb = np.array([[[10 * (r * 3 + c) + k for k in range(3)] for c in range(3)]
                             for r in range(2)], dtype=np.uint8)

    def test_rgb8_and_bgr8_give_same_rgb(self):
        out = image_to_rgb(2, 3, 9, 'rgb8', self.rgb.tobytes())
        np.testing.assert_array_equal(out, self.rgb)
        bgr = self.rgb[:, :, ::-1].copy()
        np.testing.assert_array_equal(image_to_rgb(2, 3, 9, 'bgr8', bgr.tobytes()), self.rgb)
        self.assertTrue(out.flags['C_CONTIGUOUS'])

    def test_row_padding_and_alpha_are_dropped(self):
        # 1行の末尾に詰め物がある（step > 幅×チャンネル）場合と、BGRA。
        bgra = np.concatenate([self.rgb[:, :, ::-1], np.full((2, 3, 1), 255, np.uint8)], axis=2)
        padded = np.concatenate([bgra.reshape(2, 12), np.zeros((2, 4), np.uint8)], axis=1)
        out = image_to_rgb(2, 3, 16, 'bgra8', padded.tobytes())
        np.testing.assert_array_equal(out, self.rgb)

    def test_bad_input_is_rejected(self):
        with self.assertRaises(ValueError):
            image_to_rgb(2, 3, 9, 'mono8', bytes(6))
        with self.assertRaises(ValueError):
            image_to_rgb(2, 3, 9, 'rgb8', bytes(10))  # 短すぎる


class DrawDebugTest(unittest.TestCase):
    def test_marks_wrist_and_state_without_changing_input(self):
        rgb = np.zeros((48, 64, 3), np.uint8)
        out = draw_debug(rgb, (0.5, 0.5), True)
        self.assertEqual(rgb.sum(), 0)
        np.testing.assert_array_equal(out[0, 0], (0, 200, 0))     # 上端：手振り中は緑
        np.testing.assert_array_equal(out[24, 31], (0, 200, 0))   # 手首の四角
        out = draw_debug(rgb, None, False)
        np.testing.assert_array_equal(out[0, 0], (120, 120, 120))  # 手振りなしは灰
        self.assertEqual(out[8:].sum(), 0)                         # 手がなければ四角なし

    def test_axis_line_is_drawn_through_wrist(self):
        rgb = np.zeros((48, 64, 3), np.uint8)
        out = draw_debug(rgb, (0.5, 0.5), False, axis=(0.0, 1.0))  # 縦向き
        np.testing.assert_array_equal(out[44, 31], (255, 255, 255))  # 手首の下にも線
        np.testing.assert_array_equal(out[24, 50], (0, 0, 0))        # 横には線がない


def textured(width=320, height=240, seed=0):
    """机の木目の代わりの模様（ランダムな明るさの四角）。"""
    rng = np.random.default_rng(seed)
    small = rng.integers(0, 255, (height // 8, width // 8), dtype=np.uint8)
    return cv2.GaussianBlur(cv2.resize(small, (width, height), interpolation=cv2.INTER_NEAREST), (5, 5), 0)


def warp(gray, matrix):
    return cv2.warpAffine(gray, np.array(matrix, np.float32), gray.shape[::-1],
                          borderMode=cv2.BORDER_REFLECT)


class CameraMotionTest(unittest.TestCase):
    def test_shift_of_background_is_measured(self):
        before = textured()
        after = warp(before, [[1, 0, 6], [0, 1, -4]])
        matrix = estimate_camera_motion(before, after)
        self.assertIsNotNone(matrix)
        self.assertAlmostEqual(matrix[0][2], 6, delta=0.5)
        self.assertAlmostEqual(matrix[1][2], -4, delta=0.5)

    def test_rotation_is_measured(self):
        before = textured()
        rotation = cv2.getRotationMatrix2D((160, 120), 3.0, 1.0)  # 3°
        matrix = estimate_camera_motion(before, warp(before, rotation))
        self.assertIsNotNone(matrix)
        np.testing.assert_allclose(matrix, rotation, atol=0.6)

    def test_hand_region_is_ignored(self):
        # 背景は止まっていて、手（明るい四角）だけが大きく動く。手の四角を除けば「動いていない」と出る。
        before = textured()
        after = before.copy()
        before[80:160, 100:180] = 250
        after[80:160, 130:210] = 250
        matrix = estimate_camera_motion(before, after, exclude=(90, 70, 220, 170))
        self.assertIsNotNone(matrix)
        self.assertLess(np.hypot(matrix[0][2], matrix[1][2]), 0.5)

    def test_plain_background_cannot_be_measured(self):
        flat = np.full((240, 320), 128, np.uint8)
        self.assertIsNone(estimate_camera_motion(flat, flat))

    def test_units_and_hand_box(self):
        self.assertEqual(to_width_units([[1, 0, 32], [0, 1, -16]], 320), [[1, 0, 0.1], [0, 1, -0.05]])
        points = [SimpleNamespace(x=x, y=y) for x, y in ((0.4, 0.4), (0.6, 0.6))]
        x0, y0, x1, y1 = hand_box(points, 320, 240)
        self.assertLess(x0, 128)
        self.assertGreater(x1, 192)
        self.assertGreaterEqual(x0, 0)
        self.assertLessEqual(y1, 240)


class FrameStatsTest(unittest.TestCase):
    def test_summary_every_period(self):
        stats = FrameStats(5.0, 'MediaPipe')
        summaries = [stats.add(i / 10, 20.0 + i % 2, 30.0, 12.0) for i in range(51)]
        self.assertTrue(all(s is None for s in summaries[:50]))
        self.assertIn('10.0 コマ/秒', summaries[50])
        self.assertIn('うちMediaPipe 平均 12.0 ms', summaries[50])
        self.assertIn('遅れ 平均 30 ms', summaries[50])
        self.assertIsNone(stats.add(5.1, 1.0))  # 次の区切りまで出さない

    def test_zero_period_disables(self):
        stats = FrameStats(0.0)
        self.assertIsNone(stats.add(0.0, 1.0))
        self.assertIsNone(stats.add(10.0, 1.0))


class ArmJointSpeedTest(unittest.TestCase):
    NAMES = ['crane_x7_shoulder_fixed_part_pan_joint', 'crane_x7_shoulder_revolute_part_tilt_joint',
             'crane_x7_gripper_finger_a_joint']

    def test_uses_velocity_without_gripper(self):
        msg = JointState(name=self.NAMES, position=[0., 0., 0.], velocity=[0.3, 0.4, 5.0])
        self.assertAlmostEqual(arm_joint_speed(msg, None, 0.0), 0.5)  # グリッパーの 5.0 は入れない

    def test_falls_back_to_position_difference(self):
        msg = JointState(name=self.NAMES, position=[0.1, 0.0, 1.0])
        self.assertIsNone(arm_joint_speed(msg, None, 1.0))
        previous = (0.9, {self.NAMES[0]: 0.09, self.NAMES[1]: 0.0, self.NAMES[2]: 0.0})
        self.assertAlmostEqual(arm_joint_speed(msg, previous, 1.0), 0.1)


class PausedDrawTest(unittest.TestCase):
    def test_paused_bar_is_blue(self):
        out = draw_debug(np.zeros((48, 64, 3), np.uint8), (0.5, 0.5), False, paused=True)
        np.testing.assert_array_equal(out[0, 0], (0, 120, 255))


class WristPointTest(unittest.TestCase):
    def test_height_is_scaled_to_width_units(self):
        # 640×480 で画面の下端は y=1 → 幅の単位では 0.75。縦に 8% 振るには幅の 8% と同じ画素が要る。
        self.assertEqual(wrist_point(0.25, 1.0, 640, 480), (0.25, 0.75))


if __name__ == '__main__':
    unittest.main()
