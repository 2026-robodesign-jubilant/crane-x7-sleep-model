"""手振りの判定（切り返し回数）と、/wake を出す間隔。ROS・MediaPipe に依存しない。

手首の位置 (x, y) を時刻つきで受け取る。単位はどちらも「画面の幅を 1」にそろえる
（y は画面の高さで割った値に 高さ/幅 を掛けておく）。こうすると、どの向きに振っても
「画面幅の 8%」が同じ距離になる。

1. 直近の手首の位置から、いちばん大きく揺れている向き（主成分の向き）を求める。
   カメラが回って付いていても、斜めに振っても、その向きに沿って数えられる。
2. 位置をその向きに並べ直し（射影）、向きを変えた回数（切り返し）を数える。
   小さな揺れを数えないよう、端から amplitude 以上戻ったときだけ切り返しと数える。
3. 直近 window 秒に切り返しが min_reversals 回以上あれば手振り。
"""

from collections import deque
import math


def principal_axis(points):
    """点の集まりがいちばん長く伸びている向きの単位ベクトル (dx, dy) を返す（2次元の主成分分析）。"""
    if len(points) < 2:
        return (1.0, 0.0)
    n = len(points)
    mx = sum(x for x, _ in points) / n
    my = sum(y for _, y in points) / n
    cxx = sum((x - mx) ** 2 for x, _ in points) / n
    cyy = sum((y - my) ** 2 for _, y in points) / n
    cxy = sum((x - mx) * (y - my) for x, y in points) / n
    angle = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)  # 分散が最大になる角度
    return (math.cos(angle), math.sin(angle))


def reversal_times(times, values, amplitude):
    """1本の向きに並べた位置 values から、切り返しを数えた時刻の列を返す。"""
    out = []
    direction = 0  # +1 / -1、0 はまだ決まっていない
    extreme = low = high = None
    for t, v in zip(times, values):
        if direction == 0:
            # 最初の向き：どちらかへ amplitude 以上動いたら決まる。
            low = v if low is None else min(low, v)
            high = v if high is None else max(high, v)
            if v - low >= amplitude:
                direction, extreme = +1, v
            elif high - v >= amplitude:
                direction, extreme = -1, v
        elif (v - extreme) * direction > 0:
            extreme = v  # 同じ向きにさらに進んだので、端を更新する
        elif abs(extreme - v) >= amplitude:
            out.append(t)  # 端から amplitude 以上戻った＝切り返し
            direction, extreme = -direction, v
    return out


class WaveDetector:
    def __init__(self, amplitude=0.08, window=1.5, min_reversals=2, lost_timeout=0.3):
        self.amplitude = amplitude          # 切り返しと数える戻り幅（画面幅の割合）
        self.window = window                # 切り返しを数える時間 [s]
        self.min_reversals = min_reversals  # 手振りとみなす切り返しの回数
        self.lost_timeout = lost_timeout    # 手を見失っても続きとみなす時間 [s]
        # 向きを求める・切り返しを並べ直すのに使う位置の長さ。window より前に始まった
        # 最初の振りも使えるよう、window の2倍を残す。
        self.history_seconds = 2.0 * window
        self.reset()

    def reset(self):
        self.history = deque()  # (時刻, x, y)
        self.reversals = []     # 直近の位置から数えた切り返しの時刻
        self.axis = None        # いちばん大きく揺れている向き (dx, dy)
        self.last_seen = None
        self.last_time = None

    def update(self, t, point):
        """1フレーム分を入れて、今手振りしているかを返す。point は (x, y)、手が見えなければ None。"""
        if self.last_time is not None and t < self.last_time:
            self.reset()  # 時刻が巻き戻った（再生し直しなど）
        self.last_time = t
        if point is None:
            if self.last_seen is not None and t - self.last_seen > self.lost_timeout:
                self.reset()
                self.last_time = t
            return self.waving(t)
        self.last_seen = t
        self.history.append((t, float(point[0]), float(point[1])))
        while t - self.history[0][0] > self.history_seconds:
            self.history.popleft()
        self.axis = principal_axis([(x, y) for _, x, y in self.history])
        dx, dy = self.axis
        values = [x * dx + y * dy for _, x, y in self.history]  # 向きに沿った位置（射影）
        self.reversals = reversal_times([h[0] for h in self.history], values, self.amplitude)
        return self.waving(t)

    def waving(self, t):
        recent = sum(1 for r in self.reversals if 0 <= t - r <= self.window)
        return recent >= self.min_reversals


class WakePacer:
    """手振りを認識している間、最初はすぐ、その後 interval 秒ごとに True を返す。"""

    def __init__(self, interval=0.5):
        self.interval = interval
        self.next_time = None

    def tick(self, t, waving):
        if not waving:
            self.next_time = None
            return False
        if self.next_time is None or t >= self.next_time:
            self.next_time = t + self.interval
            return True
        return False
