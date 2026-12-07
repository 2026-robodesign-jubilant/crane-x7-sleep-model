"""LED の光り方（常時点灯・まばたき＋減光・呼吸）を、ROS を起動せずに数値で確かめる。"""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from led_node import LedNode, LedPattern, PATTERN_DEFAULTS

RATE = 50.0
DT = 1.0 / RATE


def run(pattern, state, drowsiness, seconds):
    return [pattern.step(state, drowsiness, DT) for _ in range(int(round(seconds * RATE)))]


def count_blinks(values, level=0.05):
    """明るさが level 未満に下がった回数（まばたきの回数）。"""
    dips, below = 0, False
    for value in values:
        if value < level and not below:
            dips += 1
        below = value < level
    return dips


class LedPatternTest(unittest.TestCase):
    def test_awake_is_fully_on(self):
        self.assertTrue(all(v == 1.0 for v in run(LedPattern(), 'awake', 0.3, 10.0)))

    def test_drowsy_dims_with_drowsiness(self):
        levels = {}
        for s in (0.5, 0.6, 0.725, 0.85, 0.95):
            pattern = LedPattern()
            values = run(pattern, 'drowsy', s, 2.0)  # 最初のまばたき（3秒後以降）より前
            levels[s] = values[-1]
        self.assertAlmostEqual(levels[0.6], 0.8, places=6)
        self.assertAlmostEqual(levels[0.725], 0.55, places=6)
        self.assertAlmostEqual(levels[0.85], 0.3, places=6)
        # ヒステリシスで 0.4〜0.6 でもうとうとは続く。範囲外は端の明るさ。
        self.assertAlmostEqual(levels[0.5], 0.8, places=6)
        self.assertAlmostEqual(levels[0.95], 0.3, places=6)

    def test_blinks_get_slower_when_sleepier(self):
        light = run(LedPattern(), 'drowsy', 0.6, 31.0)
        deep = run(LedPattern(), 'drowsy', 0.85, 31.0)
        self.assertEqual(count_blinks(light), 10)  # 3秒おき（開始から次の開始まで）
        self.assertEqual(count_blinks(deep), 5)    # 6秒おき
        self.assertLess(min(light), 0.01)          # まばたきでほぼ消える

    def test_first_blink_comes_after_one_interval(self):
        values = run(LedPattern(), 'drowsy', 0.6, 3.5)
        first = next(i for i, v in enumerate(values) if v < 0.79) * DT
        self.assertAlmostEqual(first, 3.0, delta=2 * DT)

    def test_blink_lasts_blink_duration(self):
        values = run(LedPattern(), 'drowsy', 0.6, 4.0)
        dimmed = sum(1 for v in values if v < 0.79) * DT
        self.assertAlmostEqual(dimmed, PATTERN_DEFAULTS['blink_duration'], delta=3 * DT)

    def test_asleep_breathes_slowly(self):
        pattern = LedPattern()
        run(pattern, 'asleep', 0.95, 3.0)       # 状態が変わった直後のなじみを除く
        values = run(pattern, 'asleep', 0.95, 8.0)  # 3〜11秒：山は4秒と8秒
        self.assertAlmostEqual(max(values), 0.4, delta=0.005)
        self.assertAlmostEqual(min(values), 0.05, delta=0.005)
        # 4秒周期：明るさが最大になる時刻の間隔
        peaks = [i for i in range(1, len(values) - 1)
                 if values[i] >= values[i - 1] and values[i] > values[i + 1]]
        self.assertEqual(len(peaks), 2)
        self.assertAlmostEqual((peaks[1] - peaks[0]) * DT, 4.0, delta=2 * DT)
        self.assertEqual(count_blinks(values, level=0.01), 0)  # 睡眠中はまばたきしない

    def test_state_changes_do_not_jump(self):
        pattern = LedPattern()
        values = run(pattern, 'awake', 0.3, 1.0)
        values += run(pattern, 'drowsy', 0.84, 2.0)  # まばたき前に眠る
        values += run(pattern, 'asleep', 0.9, 6.0)
        values += run(pattern, 'awake', 0.35, 2.0)
        steps = [abs(b - a) for a, b in zip(values, values[1:])]
        self.assertLess(max(steps), 0.07)
        self.assertAlmostEqual(values[-1], 1.0, delta=0.01)  # 起きたら1秒ほどで明るさが戻る

    def test_waking_during_blink_ends_the_blink(self):
        pattern = LedPattern()
        run(pattern, 'drowsy', 0.6, 3.1)   # まばたきの途中
        self.assertIsNotNone(pattern.blink_elapsed)
        values = run(pattern, 'awake', 0.35, 1.5)
        self.assertGreater(min(values), 0.5)
        self.assertAlmostEqual(values[-1], 1.0, delta=0.01)

    def test_asleep_follows_the_body_breath(self):
        pattern = LedPattern()
        run(pattern, 'asleep', 0.95, 1.0)
        for _ in range(int(2 * RATE)):  # 体の呼吸に切り替えた直後のなじみ（時定数0.3秒）を除く
            pattern.step('asleep', 0.95, DT, 1.0)
        self.assertAlmostEqual(pattern.step('asleep', 0.95, DT, 1.0), 0.4, delta=0.005)
        for _ in range(int(RATE)):
            pattern.step('asleep', 0.95, DT, 0.0)
        self.assertAlmostEqual(pattern.step('asleep', 0.95, DT, 0.0), 0.05, delta=0.005)

    def test_switching_to_body_breath_does_not_jump(self):
        pattern = LedPattern()
        values = run(pattern, 'asleep', 0.95, 2.0)   # 自分の周期で一番暗いところ
        values += [pattern.step('asleep', 0.95, DT, 1.0) for _ in range(int(RATE))]
        values += run(pattern, 'asleep', 0.95, 1.0)  # /breath が途切れて自分の周期へ戻る
        steps = [abs(b - a) for a, b in zip(values, values[1:])]
        self.assertLess(max(steps), 0.07)

    def test_breath_is_ignored_unless_asleep(self):
        pattern = LedPattern()
        self.assertEqual(run(pattern, 'awake', 0.3, 0.5)[-1], 1.0)
        self.assertEqual(pattern.step('awake', 0.3, DT, 0.0), 1.0)

    def test_rejects_bad_parameters(self):
        for params in ({'drowsy_threshold': 0.9}, {'breath_period': 0.0},
                       {'drowsy_dim': 1.5}, {'blink_duration': 5.0}, {'unknown': 1.0},
                       {'breath_low': float('nan')}):
            with self.assertRaises(ValueError, msg=params):
                LedPattern(**params)


def fake_node(clock):
    published = []
    node = SimpleNamespace(
        pattern=LedPattern(), sleep_state='awake', drowsiness=0.6,
        last_state_ns=None, previous_update_ns=None, state_timeout_ns=int(1e9),
        breath=None, last_breath_ns=None, breath_timeout_ns=int(2e9),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=clock[0])),
        get_logger=lambda: SimpleNamespace(info=lambda *_, **__: None,
                                           warning=lambda *_, **__: None),
        publisher=SimpleNamespace(publish=lambda msg: published.append(msg.data)),
    )
    return node, published


class LedNodeTest(unittest.TestCase):
    def test_ignores_unknown_state_and_bad_drowsiness(self):
        clock = [0]
        node, _ = fake_node(clock)
        LedNode.on_sleep_state(node, SimpleNamespace(data='sleepy'))
        LedNode.on_drowsiness(node, SimpleNamespace(data=float('nan')))
        self.assertEqual(node.sleep_state, 'awake')
        self.assertEqual(node.drowsiness, 0.6)
        LedNode.on_sleep_state(node, SimpleNamespace(data='asleep'))
        LedNode.on_drowsiness(node, SimpleNamespace(data=1.7))
        self.assertEqual(node.sleep_state, 'asleep')
        self.assertEqual(node.drowsiness, 1.0)

    def test_update_uses_clock_and_skips_time_reversal(self):
        clock = [5_000_000_000]
        node, published = fake_node(clock)
        LedNode.on_sleep_state(node, SimpleNamespace(data='asleep'))
        LedNode.update(node)
        self.assertEqual(node.pattern.time_in_state, 0.0)
        clock[0] += 1_000_000_000
        LedNode.update(node)
        self.assertAlmostEqual(node.pattern.time_in_state, 1.0)
        clock[0] -= 3_000_000_000  # 巻き戻り：進めない
        LedNode.update(node)
        self.assertAlmostEqual(node.pattern.time_in_state, 1.0)
        self.assertEqual(len(published), 3)

    def test_uses_fresh_breath_and_falls_back_when_it_stops(self):
        clock = [0]
        node, published = fake_node(clock)
        LedNode.on_sleep_state(node, SimpleNamespace(data='asleep'))
        LedNode.on_breath(node, SimpleNamespace(data=1.0))
        LedNode.update(node)
        self.assertEqual(node.pattern.source, 'motion')
        clock[0] += 2_500_000_000  # breath_timeout（2秒）を過ぎた
        LedNode.on_sleep_state(node, SimpleNamespace(data='asleep'))
        LedNode.update(node)
        self.assertEqual(node.pattern.source, 'own')
        LedNode.on_breath(node, SimpleNamespace(data=float('nan')))  # 無視
        self.assertEqual(node.breath, 1.0)
        self.assertTrue(all(0.0 <= v <= 1.0 for v in published))


if __name__ == '__main__':
    unittest.main()
