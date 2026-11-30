"""cv_bridge の代わりの画像変換と、確認用画像の描画を確かめる（MediaPipe は使わない）。"""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wave_wake_node import FrameStats, draw_debug, image_to_rgb, wrist_point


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


class WristPointTest(unittest.TestCase):
    def test_height_is_scaled_to_width_units(self):
        # 640×480 で画面の下端は y=1 → 幅の単位では 0.75。縦に 8% 振るには幅の 8% と同じ画素が要る。
        self.assertEqual(wrist_point(0.25, 1.0, 640, 480), (0.25, 0.75))


if __name__ == '__main__':
    unittest.main()
