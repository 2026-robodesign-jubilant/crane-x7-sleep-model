#!/usr/bin/env python3
"""/sleep_state に応じた睡眠表現。

awake: 起きている姿勢へ戻る。drowsy: 先端を真下に向けた姿勢で、肩と手首を連動させて
うとうとする（だんだん速く沈み、素早く戻る）。
asleep: うとうとの1回を終えたら、その中心（睡眠姿勢）から呼吸する（吸うと肩が2°上がる。/breath を配信）。
"""

import math
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
import rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectoryPoint

from drowsiness_expression import DrowsinessExpression, JOINTS

SLEEP_STATES = ('awake', 'drowsy', 'asleep')


# 肩・肘・手首の角度の合計。−180°で先端が真下、−165°は真下から15°前向き。
# 先端に RealSense とライトを付けたあとは、手首を約60°より深く曲げるとライト側が前腕に寄る。
# 真下向きのままだと腕全体を下げるしかなく、うとうとの底で指先が机から約6〜7 cmになった（2026-12-14 実機）。
# 15°前へ傾けると約14 cmになる（かいとさんが選択）。
TIP_PITCH = math.radians(-165)


def sleep_pose(origin):
    """肩0°・肘−105°・手首−60°、手先の回転0°。先端は真下から15°前向き。

    手先は回さず、RealSense が上・ライトが下の向きのまま使う（先端の板は手先を約80°回すと腕に当たる）。
    """
    return [origin[0], 0.0, 0.0, math.radians(-105),
            0.0, TIP_PITCH - math.radians(-105), 0.0]


def waiting_pose(origin):
    """睡眠姿勢から肩を10°起こし、肘を10°深く曲げて先端の向きを保つ待機姿勢（肩10°・肘−115°・手首−60°）。"""
    pose = sleep_pose(origin)
    pose[1] += math.radians(10)
    pose[3] -= math.radians(10)
    return pose


# うとうと1回の形（2026-12-07にかいとさんが選択）：だんだん速く沈む → 素早く中心を越えて戻る → ゆっくり中心へ。
NOD_RISE_TIME = 0.8       # 素早く戻る時間 [s]
NOD_OVERSHOOT = 0.5       # 戻るときに中心を越える量（沈む深さに対する割合）
NOD_SINK_SHARE = 0.7      # 戻る時間を除いた残りのうち、沈むのに使う割合


def smoothstep(u):
    """0→1 を速度・加速度0で始まり、速度・加速度0で終わる5次式。"""
    return u**3 * (10 - 15 * u + 6 * u**2)


def smoothstep_rate(u):
    return 30 * u**2 * (1 - u)**2


def nod_offset(t, depth, period):
    """肩の中心からの角度と角速度 [rad, rad/s]。負が下（肩の角度を小さくすると先端が下がる）。"""
    if period <= 2 * NOD_RISE_TIME:
        raise ValueError(f'周期は{2 * NOD_RISE_TIME:g}秒より長くしてください')
    sink = NOD_SINK_SHARE * (period - NOD_RISE_TIME)
    settle = period - sink - NOD_RISE_TIME
    top = depth * NOD_OVERSHOOT
    if t < sink:
        # smoothstep(u²)：最初はほとんど動かず、後半で速く落ちて、底で止まる。
        u = t / sink
        return -depth * smoothstep(u * u), -depth * smoothstep_rate(u * u) * 2 * u / sink
    t -= sink
    if t < NOD_RISE_TIME:
        u = t / NOD_RISE_TIME
        return (-depth + (depth + top) * smoothstep(u),
                (depth + top) * smoothstep_rate(u) / NOD_RISE_TIME)
    u = min(1.0, (t - NOD_RISE_TIME) / settle)
    return top * (1 - smoothstep(u)), -top * smoothstep_rate(u) / settle


def shoulder_cycle(center, period, offset):
    """睡眠姿勢から始まり睡眠姿勢で終わる肩の軌道。offset(t) は (角度, 角速度)。他の関節は保持する。"""
    points = []
    count = max(80, math.ceil(period * 20))
    for i in range(count + 1):
        t = period * i / count
        positions = list(center)
        velocities = [0.0] * len(JOINTS)
        if i not in (0, count):
            angle, velocities[1] = offset(t)
            positions[1] += angle
        ns = round((t + 0.1) * 1e9)
        points.append(JointTrajectoryPoint(
            positions=positions, velocities=velocities,
            time_from_start=Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)))
    return points


def nod_cycle(center, depth, period):
    """うとうと1回分の肩の軌道。"""
    return shoulder_cycle(center, period, lambda t: nod_offset(t, depth, period))


# 眠っている間の呼吸（2026-12-07にかいとさんが選択）：肩で、幅は±1°（合計2°）。
# 吐ききった位置を睡眠姿勢（中心）にして、吸うと上がる。合計4秒は LED の breath_period と同じ。
# 吸う1.5秒だと肩と手首を合わせた速さが約0.052 rad/s になり、手振り検出の「動いている」0.05を超えるため1.8秒。
BREATH_RISE_DEG = 2.0
BREATH_INHALE = 1.8
BREATH_EXHALE = 2.2


def breath_fill(t):
    """吸い込んだ量（0＝吐ききった、1＝吸いきった）と、その時間変化 [1/s]。t は1回の呼吸の始めから。"""
    if t <= 0 or t >= BREATH_INHALE + BREATH_EXHALE:
        return 0.0, 0.0
    if t < BREATH_INHALE:
        u, duration, sign = t / BREATH_INHALE, BREATH_INHALE, 1.0
    else:
        u, duration, sign = (t - BREATH_INHALE) / BREATH_EXHALE, BREATH_EXHALE, -1.0
    # 半分のcos：両端で速度0、真ん中で最も速い。吐くときは 1→0。
    fill = (1 - math.cos(math.pi * u)) / 2
    rate = math.pi / 2 * math.sin(math.pi * u) / duration
    return (fill, rate) if sign > 0 else (1 - fill, -rate)


def breath_cycle(center, bounds):
    """呼吸1回分。睡眠姿勢から吸って上がり、吐いて睡眠姿勢へ戻る。手首で先端の向きを保つ。"""
    rise = math.radians(BREATH_RISE_DEG)

    def offset(t):
        fill, rate = breath_fill(t)
        return rise * fill, rise * rate
    return follow_with_wrist(
        shoulder_cycle(center, BREATH_INHALE + BREATH_EXHALE, offset), center, bounds)


def sleep_cycle(center, amplitude, period, bounds):
    """amplitude は沈む深さ。戻るときはその NOD_OVERSHOOT 倍だけ中心より上へ行く。"""
    if not 0 < amplitude:
        raise ValueError('沈む深さは正の値にしてください')
    return follow_with_wrist(nod_cycle(center, amplitude, period), center, bounds)


def follow_with_wrist(points, center, bounds):
    for point in points:
        # 肩の傾きの変化を手首で打ち消し、先端は真下を向いたまま。
        point.positions[5] = center[5] - (point.positions[1] - center[1])
        point.velocities[5] = -point.velocities[1]
        for i, (lower, upper, velocity) in enumerate(bounds):
            if not lower <= point.positions[i] <= upper:
                raise ValueError(f'{JOINTS[i]}: 睡眠動作が可動域を超えます')
            if abs(point.velocities[i]) > velocity:
                raise ValueError(f'{JOINTS[i]}: 睡眠動作が速度上限を超えます')
    return points


class SleepExpression(DrowsinessExpression):
    def __init__(self, node_name='sleep_expression'):
        super().__init__(node_name=node_name, amplitude_deg=3.0, period=6.0)
        from rcl_interfaces.msg import ParameterDescriptor
        for name, value in [('velocity_scaling', 0.2), ('acceleration_scaling', 0.1)]:
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
            scale = self.get_parameter(name).value
            if not math.isfinite(scale) or not 0 < scale <= 1:
                raise ValueError(f'{name} must be in (0, 1]')
        self.bounds = None
        self.awake_pose = None
        self.sleep_center = None
        self.sleeping = False
        self.motion_kind = None
        self.motion_start = None
        self.startup_attempted = False
        # 呼吸の吸い込んだ量（0〜1）。LEDノードがこれに合わせて明暗する。
        self.breath = self.create_publisher(Float32, '/breath', 10)
        # 状態の判定は眠気ノードが行う。このノードは /sleep_state を受け取って動くだけ。
        self.sleep_state = None
        self.state_stamp = None
        self.create_subscription(String, '/sleep_state', self.on_sleep_state, 10)
        self.planner = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.get_logger().info('睡眠表現: drowsyで頭を下げてうとうと、asleepで呼吸、awakeで戻ります')

    def on_drowsiness(self, msg):
        # 眠気の値は鮮度の確認に使う。失敗後の再開は on_sleep_state の awake で判断する。
        if math.isfinite(msg.data):
            self.sleepiness = min(1.0, max(0.0, msg.data))
            self.sleep_stamp = self.now()

    def on_sleep_state(self, msg):
        if msg.data not in SLEEP_STATES:
            self.get_logger().warning(f'未知の状態を無視します: {msg.data!r}',
                                      throttle_duration_sec=5.0)
            return
        if msg.data != self.sleep_state:
            self.get_logger().info(f'状態: {self.sleep_state} -> {msg.data}')
        self.sleep_state = msg.data
        self.state_stamp = self.now()
        if msg.data == 'awake':
            # 失敗で止まった表現は、一度起きてから再開する。
            self.blocked = False

    def inputs_fresh(self, now):
        return (DrowsinessExpression.inputs_fresh(self, now) and self.state_stamp is not None
                and 0 <= now - self.state_stamp < 1.0)

    def on_description(self, msg):
        super().on_description(msg)
        try:
            root = ET.fromstring(msg.data)
            self.bounds = []
            for name in JOINTS:
                limit = root.find(f"./joint[@name='{name}']/limit")
                self.bounds.append(tuple(float(limit.attrib[key])
                                         for key in ('lower', 'upper', 'velocity')))
        except (ET.ParseError, AttributeError, KeyError, ValueError):
            self.model_verified = False
            self.bounds = None

    @staticmethod
    def robot_state(positions):
        return RobotState(joint_state=JointState(name=JOINTS, position=list(positions)),
                          is_diff=True)

    def update(self):
        now = self.now()
        if self.last_tick is not None and now < self.last_tick:
            self.sleep_stamp = self.joint_stamp = None
            self.next_start = now
        self.last_tick = now
        if self.active:
            self.expression.publish(Bool(data=True))
        fresh = self.inputs_fresh(now)
        if (not fresh or not self.model_verified) and self.goal_handle is not None:
            if not self.cancel_requested:
                self.cancel_requested = True
                self.goal_handle.cancel_goal_async()
        if self.pending or self.goal_handle is not None or now < self.next_start:
            return
        if self.active:
            self.active = False
            self.expression.publish(Bool(data=False))
        if (self.blocked or not fresh or not self.model_verified or self.bounds is None
                or not self.arm.server_is_ready()):
            return
        if not self.planner.service_is_ready() or not self.validity.service_is_ready():
            self.get_logger().warning('MoveItの計画・衝突確認サービスを待っています',
                                      throttle_duration_sec=5.0)
            return
        if not self.startup_attempted:
            # 起動後に一度だけ近くへ移動する。手動操作の割り込み後は取り返さない。
            self.startup_attempted = True
            self.plan_pose(waiting_pose(self.positions), 'waiting')
            return
        if self.sleep_state not in ('drowsy', 'asleep'):
            if self.sleeping:
                self.plan_pose(self.awake_pose, 'waking')
            return
        if self.sleeping and self.sleep_state == 'asleep':
            # うとうとは中心で終わるので、ここに来たときは睡眠姿勢。そこから呼吸を1回ずつ送る。
            # 呼吸はゆっくり小さいので /expression_active を出さない（手振り検出を止めない。2026-12-07）。
            try:
                points = self.make_breath_cycle()
            except ValueError as error:
                self.fail(error)
                return
            self.pending = True
            self.check_cycle(points, 0, 'breath')
            return
        if not self.sleeping:
            self.awake_pose = list(self.positions)
            self.sleep_center = sleep_pose(self.awake_pose)
            try:
                # 中心だけでなく、揺れの両端も可動域に入ることを確認。
                sleep_cycle(self.sleep_center, self.amplitude, self.period, self.bounds)
            except ValueError as error:
                self.fail(error)
                return
            self.plan_pose(self.sleep_center, 'lowering')
        else:
            try:
                points = self.make_sleep_cycle()
            except ValueError as error:
                self.fail(error)
                return
            self.pending = True
            self.active = True
            self.expression.publish(Bool(data=True))
            self.check_cycle(points, 0)

    def make_sleep_cycle(self):
        return sleep_cycle(self.sleep_center, self.amplitude, self.period, self.bounds)

    def make_breath_cycle(self):
        return breath_cycle(self.sleep_center, self.bounds)

    def fail(self, error):
        self.get_logger().error(str(error))
        self.pending = False
        self.blocked = True
        self.next_start = self.now() + 0.3

    def plan_pose(self, target, kind):
        if not self.planner.service_is_ready():
            return
        self.pending = True
        self.active = True
        self.expression.publish(Bool(data=True))
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = 'arm'
        plan.pipeline_id = 'ompl'
        plan.num_planning_attempts = 3
        plan.allowed_planning_time = 5.0
        plan.max_velocity_scaling_factor = self.get_parameter('velocity_scaling').value
        plan.max_acceleration_scaling_factor = self.get_parameter('acceleration_scaling').value
        plan.start_state = self.robot_state(self.positions)
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=value, tolerance_above=.001,
                            tolerance_below=.001, weight=1.0)
            for name, value in zip(JOINTS, target)])]

        def planned(future):
            try:
                response = future.result().motion_plan_response
                if response.error_code.val != 1:
                    raise RuntimeError(f'睡眠姿勢の計画に失敗: MoveIt {response.error_code.val}')
                if not self.inputs_fresh(self.now()) or not self.model_verified:
                    raise RuntimeError('計画中に入力が途切れたため実行しません')
                self.send_trajectory(response.trajectory.joint_trajectory, kind)
            except Exception as error:
                self.fail(error)
        self.planner.call_async(request).add_done_callback(planned)

    def check_cycle(self, points, index, kind='cycle'):
        # うとうとは drowsy の間、呼吸は asleep の間だけ送る。
        expected = 'asleep' if kind == 'breath' else 'drowsy'
        if (not self.inputs_fresh(self.now()) or not self.model_verified
                or self.sleep_state != expected):
            self.pending = False
            self.next_start = self.now() + .3
            return
        if index == len(points):
            from trajectory_msgs.msg import JointTrajectory
            self.send_trajectory(JointTrajectory(joint_names=JOINTS, points=points), kind)
            return
        request = GetStateValidity.Request()
        request.group_name = 'arm'
        request.robot_state = self.robot_state(points[index].positions)

        def checked(future):
            try:
                if not future.result().valid:
                    raise RuntimeError('睡眠動作の軌道に衝突があるため停止します')
                self.check_cycle(points, index + 1, kind)
            except Exception as error:
                self.fail(error)
        self.validity.call_async(request).add_done_callback(checked)

    def send_trajectory(self, trajectory, kind):
        self.motion_kind = kind
        self.motion_start = self.now()
        self.pending = True
        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        self.arm.send_goal_async(
            goal, feedback_callback=self.on_feedback).add_done_callback(self.on_goal)

    def on_feedback(self, message):
        if self.motion_kind == 'breath':
            # 軌道は送信から0.1秒後に始まる（shoulder_cycle の time_from_start）。
            fill, _ = breath_fill(self.now() - self.motion_start - 0.1)
            self.breath.publish(Float32(data=fill))
            return  # 呼吸は表現として差し引かない（/expression_active も出していない）
        super().on_feedback(message)

    def on_result(self, future):
        if self.motion_kind == 'breath':
            self.breath.publish(Float32(data=0.0))
        try:
            result = future.result()
            success = (result.status == GoalStatus.STATUS_SUCCEEDED
                       and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)
        except Exception:
            success = False
        super().on_result(future)
        if success and self.motion_kind == 'waiting':
            self.get_logger().info('睡眠姿勢に近い待機姿勢に到達しました')
        elif success and self.motion_kind == 'lowering':
            self.sleeping = True
            self.get_logger().info('頭を下げた睡眠姿勢に到達しました')
        elif success and self.motion_kind == 'waking':
            self.sleeping = False
            self.awake_pose = self.sleep_center = None
            self.get_logger().info('睡眠前の姿勢に戻りました')
        elif not success:
            # 手動操作が割り込んだ場合、その姿勢を取り返さない。
            self.sleeping = False
            self.awake_pose = self.sleep_center = None


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SleepExpression()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            if node.goal_handle is not None:
                future = node.goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
            node.expression.publish(Bool(data=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
