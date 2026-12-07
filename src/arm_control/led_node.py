#!/usr/bin/env python3
"""睡眠状態（/sleep_state）と眠気（/drowsiness）から LED の明るさを作り、/led_brightness に配信するROS 2ノード。

LED の機材と制御経路は未定なので、このノードは明るさ（0〜1）を出すところまで。
機材が決まったら、/led_brightness を受け取って実際に光らせる小さなノードを足す。

| 状態 | 光り方 |
|---|---|
| awake  | 常に点灯（1.0） |
| drowsy | 眠いほど暗く（S=0.6で0.8 → S=0.85で0.3）、ときどき一瞬消える“まばたき”。眠いほど間隔が長い |
| asleep | 呼吸のようにゆっくり明暗（約4秒周期、0.05〜0.4） |

asleep では、睡眠表現が配信する /breath（吸い込んだ量 0〜1）があればそれに合わせる（吸うと明るい。2026-12-07）。
breath_timeout 秒届かなければ、自分の4秒周期で明暗する。
"""

import math

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

SLEEP_STATES = ('awake', 'drowsy', 'asleep')
PATTERN_DEFAULTS = {
    # 眠気ノードと同じしきい値。うとうと中の暗さ・まばたきの間隔をこの範囲で変える。
    'drowsy_threshold': 0.6,
    'sleep_threshold': 0.85,
    'drowsy_bright': 0.8,        # うとうとに入った直後（S=drowsy_threshold）の明るさ
    'drowsy_dim': 0.3,           # 眠る直前（S=sleep_threshold）の明るさ
    'blink_interval_min': 3.0,   # うとうと直後のまばたきの間隔 [s]
    'blink_interval_max': 6.0,   # 眠る直前のまばたきの間隔 [s]
    'blink_duration': 0.3,       # まばたき1回（消えて戻るまで）[s]
    'breath_period': 4.0,        # 睡眠中の呼吸の周期 [s]
    'breath_low': 0.05,
    'breath_high': 0.4,
    'transition_tau': 0.3,       # 状態が変わったときに明るさがなじむ時定数 [s]
}


def lerp(a, b, ratio):
    return a + (b - a) * ratio


class LedPattern:
    """状態と眠気を受け取り、dt ごとの明るさ（0〜1）を返す。ROSに依存しないので単体で試せる。"""

    def __init__(self, **params):
        unknown = set(params) - set(PATTERN_DEFAULTS)
        if unknown:
            raise ValueError(f'unknown LED parameters: {sorted(unknown)}')
        self.p = {**PATTERN_DEFAULTS, **params}
        self.check()
        self.state = None
        self.time_in_state = 0.0
        self.blink_phase = 0.0      # 0→1 で次のまばたき。眠気で進む速さが変わる
        self.blink_elapsed = None   # まばたき中なら開始からの時間
        self.base = None            # まばたきを除いた明るさ
        self.source = None          # 睡眠中の明暗のもと（'motion'＝/breath、'own'＝自分の周期）
        self.offset = 0.0           # 状態が変わった瞬間の明るさの差。時間とともに0へ減らす

    def check(self):
        p = self.p
        for name, value in p.items():
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'{name} must be finite')
        if not 0.0 <= p['drowsy_threshold'] < p['sleep_threshold'] <= 1.0:
            raise ValueError('need 0 <= drowsy_threshold < sleep_threshold <= 1')
        for name in ('drowsy_bright', 'drowsy_dim', 'breath_low', 'breath_high'):
            if not 0.0 <= p[name] <= 1.0:
                raise ValueError(f'{name} must be in [0, 1]')
        for name in ('blink_interval_min', 'blink_interval_max', 'blink_duration',
                     'breath_period', 'transition_tau'):
            if p[name] <= 0.0:
                raise ValueError(f'{name} must be positive')
        if p['blink_duration'] >= p['blink_interval_min']:
            raise ValueError('blink_duration must be shorter than blink_interval_min')

    def depth(self, drowsiness):
        """うとうとの深さ。drowsy_threshold で0、sleep_threshold で1（範囲外は0か1）。"""
        p = self.p
        ratio = (drowsiness - p['drowsy_threshold']) / (p['sleep_threshold'] - p['drowsy_threshold'])
        return min(max(ratio, 0.0), 1.0)

    def target(self, state, drowsiness, breath=None):
        p = self.p
        if state == 'drowsy':
            return lerp(p['drowsy_bright'], p['drowsy_dim'], self.depth(drowsiness))
        if state == 'asleep' and breath is not None:
            # 体の呼吸に合わせる：吸いきって明るく、吐ききって暗く。
            return lerp(p['breath_low'], p['breath_high'], min(max(breath, 0.0), 1.0))
        if state == 'asleep':
            # 眠った瞬間は明るいほう（breath_high）から始め、うとうとの暗さから飛ばないようにする。
            wave = (1.0 + math.cos(2.0 * math.pi * self.time_in_state / p['breath_period'])) / 2.0
            return lerp(p['breath_low'], p['breath_high'], wave)
        return 1.0

    def blink_factor(self, state, drowsiness, dt):
        """まばたきの掛け算（1＝そのまま、0＝消える）。うとうと中だけ。"""
        p = self.p
        if state != 'drowsy':
            self.blink_phase, self.blink_elapsed = 0.0, None
            return 1.0
        # 間隔は「まばたきの開始から次の開始まで」。まばたき中も進める。
        interval = lerp(p['blink_interval_min'], p['blink_interval_max'], self.depth(drowsiness))
        self.blink_phase += dt / interval
        if self.blink_elapsed is not None:
            self.blink_elapsed += dt
            if self.blink_elapsed >= p['blink_duration']:
                self.blink_elapsed = None
        if self.blink_elapsed is None:
            if self.blink_phase < 1.0:
                return 1.0
            self.blink_phase -= 1.0
            self.blink_elapsed = 0.0
        # 1 → 0 → 1 となめらかに閉じて開く。
        return (1.0 + math.cos(2.0 * math.pi * self.blink_elapsed / p['blink_duration'])) / 2.0

    def step(self, state, drowsiness, dt, breath=None):
        """breath は体の呼吸の吸い込んだ量（0〜1）。None なら自分の周期で明暗する。"""
        changed = state != self.state
        if changed:
            self.state, self.time_in_state = state, 0.0
            self.blink_phase, self.blink_elapsed = 0.0, None
        else:
            self.time_in_state += dt
        source = 'motion' if state == 'asleep' and breath is not None else 'own'
        switched = source != self.source
        self.source = source
        target = self.target(state, drowsiness, breath)
        if (changed or switched) and self.base is not None:
            # 切り替え直前の明るさとの差だけを残し、時定数 transition_tau で消す。
            # 呼吸の波そのものには遅れをかけない。体の呼吸に合わせ始めたときも同じ。
            self.offset = self.base - target
        else:
            self.offset *= math.exp(-dt / self.p['transition_tau'])
        self.base = target + self.offset
        brightness = self.base * self.blink_factor(state, drowsiness, dt)
        return min(max(brightness, 0.0), 1.0)


class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        read_only = ParameterDescriptor(description='起動時に設定する。', read_only=True)
        self.declare_parameter('update_rate', 50.0, read_only)
        self.declare_parameter('state_timeout', 1.0, read_only)
        # 呼吸と呼吸の間（衝突確認など）は0.5秒ほど届かない。それより長く途切れたら自分の周期に戻る。
        self.declare_parameter('breath_timeout', 2.0, read_only)
        for name, default in PATTERN_DEFAULTS.items():
            self.declare_parameter(name, default, read_only)
        rate = self.get_parameter('update_rate').value
        if not (isinstance(rate, (int, float)) and math.isfinite(rate) and rate > 0.0):
            raise ValueError('update_rate must be positive')
        self.pattern = LedPattern(**{name: self.get_parameter(name).value for name in PATTERN_DEFAULTS})
        self.state_timeout_ns = int(self.get_parameter('state_timeout').value * 1e9)
        self.breath_timeout_ns = int(self.get_parameter('breath_timeout').value * 1e9)
        self.breath = None
        self.last_breath_ns = None

        # 眠気ノードの初期状態と同じ awake から始める（届くまでは常に点灯）。
        self.sleep_state = 'awake'
        self.drowsiness = self.pattern.p['drowsy_threshold']
        self.last_state_ns = None
        self.previous_update_ns = None
        self.create_subscription(String, '/sleep_state', self.on_sleep_state, 10)
        self.create_subscription(Float32, '/drowsiness', self.on_drowsiness, 10)
        self.create_subscription(Float32, '/breath', self.on_breath, 10)
        self.publisher = self.create_publisher(Float32, '/led_brightness', 10)
        self.timer = self.create_timer(1.0 / rate, self.update)
        self.get_logger().info('Publishing /led_brightness (0-1) from /sleep_state and /drowsiness')

    def on_sleep_state(self, msg):
        if msg.data not in SLEEP_STATES:
            self.get_logger().warning(f'Ignoring unknown sleep state {msg.data!r}',
                                      throttle_duration_sec=1.0)
            return
        if msg.data != self.sleep_state:
            self.get_logger().info(f'LED pattern: {self.sleep_state} -> {msg.data}')
        self.sleep_state = msg.data
        self.last_state_ns = self.get_clock().now().nanoseconds

    def on_drowsiness(self, msg):
        if math.isfinite(msg.data):
            self.drowsiness = min(max(msg.data, 0.0), 1.0)

    def on_breath(self, msg):
        if math.isfinite(msg.data):
            self.breath = min(max(msg.data, 0.0), 1.0)
            self.last_breath_ns = self.get_clock().now().nanoseconds

    def update(self):
        now_ns = self.get_clock().now().nanoseconds
        dt = 0.0
        # /clock の最初の受信や時刻の巻き戻りでは進めない。
        if self.previous_update_ns is not None and now_ns > self.previous_update_ns:
            dt = (now_ns - self.previous_update_ns) * 1e-9
        self.previous_update_ns = now_ns
        if self.last_state_ns is not None and now_ns - self.last_state_ns > self.state_timeout_ns:
            # 眠気ノードが止まっても、最後の状態の光り方を続ける（LEDは動作の安全に関わらない）。
            self.get_logger().warning('No /sleep_state recently; keeping the last LED pattern',
                                      throttle_duration_sec=5.0)
        breath = None
        if (self.last_breath_ns is not None
                and 0 <= now_ns - self.last_breath_ns <= self.breath_timeout_ns):
            breath = self.breath
        brightness = self.pattern.step(self.sleep_state, self.drowsiness, dt, breath)
        self.publisher.publish(Float32(data=brightness))


def main():
    rclpy.init()
    node = LedNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
