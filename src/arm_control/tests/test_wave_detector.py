"""手振り判定（いちばん大きく揺れる向きでの切り返し回数）と /wake の間隔を、合成した手首の動きで確かめる。"""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wave_detector import WakePacer, WaveDetector, principal_axis, reversal_times

FPS = 30.0


def run(detector, positions, start=0.0):
    """positions（(x, y) か None の列）を 30 fps で入れ、(時刻, 判定) の列を返す。"""
    results = []
    for i, point in enumerate(positions):
        t = start + i / FPS
        results.append((t, detector.update(t, point)))
    return results


def sway(freq, half_width, seconds, angle_deg=0.0, center=(0.5, 0.4)):
    """angle_deg の向きに sin で振る。half_width は中心からの片側の振れ（画面幅の割合）。"""
    dx, dy = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    points = []
    for i in range(int(seconds * FPS)):
        s = half_width * math.sin(2 * math.pi * freq * i / FPS)
        points.append((center[0] + s * dx, center[1] + s * dy))
    return points


def line(start, end, frames):
    return [(start[0] + (end[0] - start[0]) * i / frames,
             start[1] + (end[1] - start[1]) * i / frames) for i in range(frames)]


def first_true(results):
    return next((t for t, waving in results if waving), None)


class PrincipalAxisTest(unittest.TestCase):
    def test_axis_follows_the_long_direction(self):
        for angle in (0, 30, 45, 90, 135):
            with self.subTest(angle=angle):
                dx, dy = principal_axis(sway(2.0, 0.05, 1.0, angle))
                # 向きの符号は決まらないので、角度の差を 180° で見る
                found = math.degrees(math.atan2(dy, dx)) % 180
                self.assertAlmostEqual(found, angle % 180, delta=1.0)

    def test_reversals_in_one_dimension(self):
        times = [0, 1, 2, 3, 4, 5]
        # 0→0.2（上り）→0（下り、時刻3で切り返し）→0.1（上り、時刻5で切り返し）
        self.assertEqual(reversal_times(times, [0, .1, .2, .1, 0, .1], .08), [3, 5])
        self.assertEqual(reversal_times(times, [0, .1, .2, .1, 0, .05], .08), [3])  # 最後の戻りが8%未満
        self.assertEqual(reversal_times(times, [0, .03, 0, .03, 0, .03], .08), [])


class WaveDetectorTest(unittest.TestCase):
    def test_wave_in_any_direction_is_detected_quickly(self):
        # 2 Hz・片側 5%（端から端まで 10%）の手振りは、左右・上下・斜めのどれでも1秒以内に手振り。
        for angle in (0, 90, 45, 30, 120):
            with self.subTest(angle=angle):
                results = run(WaveDetector(), sway(2.0, 0.05, 3.0, angle))
                self.assertIsNotNone(first_true(results))
                self.assertLess(first_true(results), 1.0)
                self.assertTrue(results[-1][1])

    def test_small_jitter_is_not_a_wave(self):
        # 端から端まで 6%（8%未満）の小刻みな揺れは、どの向きでも数えない。
        for angle in (0, 45, 90):
            with self.subTest(angle=angle):
                self.assertIsNone(first_true(run(WaveDetector(), sway(3.0, 0.03, 3.0, angle))))

    def test_single_swipe_is_not_a_wave(self):
        # 片道だけ（書類をどける動きなど）は切り返しがないので手振りではない。
        for end in ((0.8, 0.4), (0.5, 0.9), (0.9, 0.9)):
            swipe = line((0.2, 0.2), end, 30) + [end] * 30
            self.assertIsNone(first_true(run(WaveDetector(), swipe)))

    def test_one_back_and_forth_is_not_enough(self):
        # 行って戻るだけ（切り返し1回）では足りない。2回目の切り返しで手振りになる。
        a, b = (0.3, 0.3), (0.5, 0.5)  # 斜め
        there_and_back = line(a, b, 15) + line(b, a, 15) + [a] * 30
        self.assertIsNone(first_true(run(WaveDetector(), there_and_back)))
        third_leg = there_and_back[:30] + line(a, b, 15)
        self.assertIsNotNone(first_true(run(WaveDetector(), third_leg)))

    def test_slow_reversals_outside_window_do_not_count(self):
        # 切り返しの間隔が1.5秒より長い（0.25 Hz）と、2回がそろわない。
        self.assertIsNone(first_true(run(WaveDetector(), sway(0.25, 0.2, 8.0, 60))))

    def test_slow_drift_like_the_arm_sway_is_not_a_wave(self):
        # 揺れ（6秒周期）でカメラが動き、止まっている手が画面上で片側3%ほど動く場合。
        self.assertIsNone(first_true(run(WaveDetector(), sway(1 / 6, 0.03, 12.0, 20))))

    def test_wave_after_moving_elsewhere_is_still_found(self):
        # 横に大きく動かしたあと、縦に振る。古い動きに引っぱられずに数える。
        moves = line((0.1, 0.5), (0.9, 0.5), 30) + sway(2.0, 0.05, 3.0, 90, center=(0.9, 0.5))
        results = run(WaveDetector(), moves)
        self.assertTrue(results[-1][1])

    def test_stops_after_waving_ends(self):
        results = run(WaveDetector(), sway(2.0, 0.05, 2.0, 45) + [(0.5, 0.4)] * int(2.0 * FPS))
        stopped = [t for t, waving in results if t > 2.0 and not waving]
        self.assertTrue(stopped)
        self.assertLessEqual(stopped[0] - 2.0, 1.5)  # 最後の切り返しから window 以内に止まる
        self.assertFalse(results[-1][1])

    def test_short_dropout_keeps_counting_but_long_loss_resets(self):
        wave = sway(2.0, 0.05, 2.0, 90)
        short_gap = wave[:20] + [None] * 5 + wave[25:]  # 約0.17秒見失う
        self.assertTrue(run(WaveDetector(), short_gap)[-1][1])
        detector = WaveDetector()
        run(detector, wave)
        run(detector, [None] * 15, start=2.0)  # 0.5秒見失う
        self.assertFalse(detector.waving(2.5))
        self.assertEqual(len(detector.history), 0)

    def test_time_going_back_resets(self):
        detector = WaveDetector()
        run(detector, sway(2.0, 0.05, 2.0), start=10.0)
        self.assertFalse(detector.update(0.0, (0.5, 0.4)))


class WakePacerTest(unittest.TestCase):
    def test_emits_at_start_then_every_half_second(self):
        pacer = WakePacer(0.5)
        times = [i / FPS for i in range(int(2.0 * FPS))]
        emitted = [t for t in times if pacer.tick(t, True)]
        self.assertEqual(emitted[0], 0.0)
        self.assertEqual(len(emitted), 4)  # 0, 0.5, 1.0, 1.5 秒
        for a, b in zip(emitted, emitted[1:]):
            self.assertAlmostEqual(b - a, 0.5, delta=1 / FPS + 1e-9)

    def test_stops_and_restarts_immediately(self):
        pacer = WakePacer(0.5)
        self.assertTrue(pacer.tick(0.0, True))
        self.assertFalse(pacer.tick(0.2, True))
        self.assertFalse(pacer.tick(0.3, False))
        self.assertTrue(pacer.tick(0.4, True))  # また振り始めたらすぐ出す


if __name__ == '__main__':
    unittest.main()
