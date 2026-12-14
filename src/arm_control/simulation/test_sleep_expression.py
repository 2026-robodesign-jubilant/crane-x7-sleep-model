"""睡眠姿勢の向きと、肩・手首の連動を検証する。"""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import Float32, String

from sleep_expression import (TIP_PITCH, BREATH_EXHALE, BREATH_INHALE, SleepExpression, breath_cycle,
                              breath_fill, sleep_cycle, sleep_pose, waiting_pose)


class SleepPoseTest(unittest.TestCase):
    def test_waiting_pose_is_close_and_points_down(self):
        origin = [.8, .4, .2, -2., .1, .4, -.3]
        waiting = waiting_pose(origin)
        sleeping = sleep_pose(origin)
        self.assertAlmostEqual(sum(waiting[i] for i in (1, 3, 5)), TIP_PITCH)
        for i in range(7):
            self.assertAlmostEqual(waiting[i] - sleeping[i],
                                   math.radians({1: 10, 3: -10}.get(i, 0)))

    def test_sleep_pose_points_down_for_different_start_poses(self):
        for origin in ([0.0] * 7, [.8, .4, .2, -2., .1, .4, -.3]):
            pose = sleep_pose(origin)
            self.assertEqual(pose[0], origin[0])
            # 手先は回さない（先端の板が、回すと腕に当たる）。
            self.assertEqual((pose[2], pose[4], pose[6]), (0., 0., 0.))
            self.assertAlmostEqual(pose[1] + pose[3] + pose[5], TIP_PITCH)

    def test_sway_keeps_tip_down(self):
        center = sleep_pose([0.] * 7)
        bounds = [(-math.pi, math.pi, 1.)] * 7
        points = sleep_cycle(center, math.radians(3), 6., bounds)
        for point in points:
            self.assertAlmostEqual(sum(point.positions[i] for i in (1, 3, 5)), TIP_PITCH)
            self.assertAlmostEqual(point.velocities[1], -point.velocities[5])
        # 3°沈み、戻るときに中心を1.5°越える（中心は睡眠姿勢の肩の角度）。
        self.assertAlmostEqual(max(p.positions[1] for p in points) - center[1], math.radians(1.5), places=4)
        self.assertAlmostEqual(min(p.positions[1] for p in points) - center[1], math.radians(-3), places=4)
        self.assertEqual(list(points[0].positions), center)
        self.assertEqual(list(points[-1].positions), center)

    def test_nod_sinks_slowly_then_rises_quickly(self):
        center = sleep_pose([0.] * 7)
        bounds = [(-math.pi, math.pi, 1.)] * 7
        points = sleep_cycle(center, math.radians(3), 6., bounds)
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 - .1 for p in points]
        shoulder = [p.positions[1] - center[1] for p in points]
        speeds = [p.velocities[1] for p in points]
        bottom = shoulder.index(min(shoulder))
        top = shoulder.index(max(shoulder))
        # 先に下がり、底から頂点までは1秒未満、沈むのは3秒以上。
        self.assertLess(shoulder[5], 0.)
        self.assertGreater(times[bottom], 3.)
        self.assertLess(times[top] - times[bottom], 1.)
        self.assertGreater(max(speeds), 4 * -min(speeds))
        # だんだん速く沈む：沈む区間の前半の速さは後半より小さい。
        half = bottom // 2
        self.assertLess(max(-v for v in speeds[:half]), max(-v for v in speeds[half:bottom]))
        # 指令速度は位置の差と食い違わない。
        for a, b in zip(points, points[1:]):
            dt = (b.time_from_start.nanosec - a.time_from_start.nanosec) * 1e-9 \
                + (b.time_from_start.sec - a.time_from_start.sec)
            mean = (b.positions[1] - a.positions[1]) / dt
            self.assertAlmostEqual(mean, (a.velocities[1] + b.velocities[1]) / 2, delta=.01)

    def test_too_short_period_is_rejected(self):
        with self.assertRaises(ValueError):
            sleep_cycle(sleep_pose([0.] * 7), math.radians(3), 1.5,
                        [(-math.pi, math.pi, 1.)] * 7)

    def test_wrist_limits_are_checked(self):
        bounds = [(-math.pi, math.pi, 1.)] * 7
        # 肩が1.5°起きると手首は1.5°深く曲がる。睡眠姿勢の手首より1°だけ深い下限では足りない。
        bounds[5] = (sleep_pose([0.] * 7)[5] - math.radians(1), math.radians(90), 1.)
        with self.assertRaises(ValueError):
            sleep_cycle(sleep_pose([0.] * 7), math.radians(3), 6., bounds)


class BreathTest(unittest.TestCase):
    def points(self):
        center = sleep_pose([0.] * 7)
        return center, breath_cycle(center, [(-math.pi, math.pi, 1.)] * 7)

    def test_breath_rises_two_degrees_from_sleep_pose_and_returns(self):
        center, points = self.points()
        shoulder = [p.positions[1] - center[1] for p in points]
        self.assertAlmostEqual(min(shoulder), 0.)
        self.assertAlmostEqual(max(shoulder), math.radians(2), places=4)
        self.assertEqual(list(points[0].positions), center)
        self.assertEqual(list(points[-1].positions), center)
        self.assertEqual(list(points[-1].velocities), [0.] * 7)
        for point in points:
            self.assertAlmostEqual(sum(point.positions[i] for i in (1, 3, 5)), TIP_PITCH)

    def test_breath_is_slower_than_the_wave_gate_threshold(self):
        # 手振り検出・活動度は関節の速さのノルムが0.05 rad/sを超えると「動いている」とみなす。
        _, points = self.points()
        fastest = max(math.hypot(*p.velocities) for p in points)
        self.assertLess(fastest, .045)

    def test_inhale_is_shorter_than_exhale(self):
        self.assertLess(BREATH_INHALE, BREATH_EXHALE)
        self.assertAlmostEqual(BREATH_INHALE + BREATH_EXHALE, 4.)  # LED の breath_period と同じ
        self.assertEqual(breath_fill(0.), (0., 0.))
        self.assertAlmostEqual(breath_fill(BREATH_INHALE)[0], 1.)
        self.assertGreater(breath_fill(BREATH_INHALE / 2)[1], 0.)
        self.assertLess(breath_fill(BREATH_INHALE + BREATH_EXHALE / 2)[1], 0.)
        self.assertEqual(breath_fill(10.), (0., 0.))


class StartupTest(unittest.TestCase):
    def make_node(self):
        node = SimpleNamespace(
            now=lambda: 10., last_tick=None, active=False, inputs_fresh=lambda now: True,
            model_verified=True, goal_handle=None, pending=False, next_start=0., blocked=False,
            bounds=[(-math.pi, math.pi, 1.)] * 7, arm=Mock(), planner=Mock(),
            validity=Mock(), expression=Mock(), get_logger=Mock(), plan_pose=Mock(),
            startup_attempted=False, sleepiness=0., sleep_state='awake', sleeping=False,
            positions=[0.] * 7, amplitude=math.radians(3), period=6.,
            make_sleep_cycle=Mock(return_value=['points']), check_cycle=Mock(),
            make_breath_cycle=Mock(return_value=['breath']),
        )
        return node

    def sleeping_node(self, state):
        node = self.make_node()
        node.startup_attempted = True
        node.sleeping = True
        node.awake_pose = waiting_pose(node.positions)
        node.sleep_center = sleep_pose(node.awake_pose)
        node.sleep_state = state
        return node

    def test_startup_moves_even_below_threshold_then_waits(self):
        node = self.make_node()
        SleepExpression.update(node)
        node.plan_pose.assert_called_once_with(waiting_pose(node.positions), 'waiting')
        SleepExpression.update(node)
        self.assertEqual(node.plan_pose.call_count, 1)

    def test_startup_waits_for_safe_inputs_and_services(self):
        for unavailable in ('model_verified', 'fresh', 'planner', 'arm'):
            node = self.make_node()
            if unavailable == 'model_verified':
                node.model_verified = False
            elif unavailable == 'fresh':
                node.inputs_fresh = lambda now: False
            elif unavailable == 'planner':
                node.planner.service_is_ready.return_value = False
            else:
                node.arm.server_is_ready.return_value = False
            SleepExpression.update(node)
            node.plan_pose.assert_not_called()
            self.assertFalse(node.startup_attempted)

    def test_drowsy_starts_sleep_from_waiting_pose(self):
        for state in ('drowsy', 'asleep'):  # 起動直後に asleep でも、まず睡眠姿勢へ下りる
            with self.subTest(state=state):
                node = self.make_node()
                node.startup_attempted = True
                node.positions = waiting_pose(node.positions)
                node.sleep_state = state
                SleepExpression.update(node)
                node.plan_pose.assert_called_once_with(sleep_pose(node.positions), 'lowering')
                self.assertEqual(node.awake_pose, node.positions)

    def test_awake_waits_and_high_drowsiness_alone_does_not_start(self):
        node = self.make_node()
        node.startup_attempted = True
        node.sleepiness = .9  # 判定は /sleep_state だけで行う
        SleepExpression.update(node)
        node.plan_pose.assert_not_called()

    def test_drowsy_sways_while_sleeping(self):
        node = self.sleeping_node('drowsy')
        SleepExpression.update(node)
        node.check_cycle.assert_called_once_with(['points'], 0)
        self.assertTrue(node.pending)

    def test_asleep_breathes_without_marking_expression_active(self):
        node = self.sleeping_node('asleep')
        SleepExpression.update(node)
        node.check_cycle.assert_called_once_with(['breath'], 0, 'breath')
        node.plan_pose.assert_not_called()
        self.assertTrue(node.pending)
        # 呼吸中も手振りを数えられるよう、表現中の印を出さない。
        self.assertFalse(node.active)
        node.expression.publish.assert_not_called()

    def test_awake_returns_to_pose_before_sleep(self):
        node = self.sleeping_node('awake')
        SleepExpression.update(node)
        node.plan_pose.assert_called_once_with(node.awake_pose, 'waking')

    def test_cycle_is_not_sent_after_leaving_drowsy(self):
        node = self.sleeping_node('asleep')
        node.send_trajectory = Mock()
        SleepExpression.check_cycle(node, ['points'], 1)
        node.send_trajectory.assert_not_called()
        self.assertFalse(node.pending)

    def test_breath_is_sent_only_while_asleep(self):
        for state, sent in (('asleep', True), ('awake', False), ('drowsy', False)):
            with self.subTest(state=state):
                node = self.sleeping_node(state)
                node.send_trajectory = Mock()
                SleepExpression.check_cycle(node, ['breath'], 1, 'breath')
                self.assertEqual(node.send_trajectory.called, sent)
                if sent:
                    self.assertEqual(node.send_trajectory.call_args.args[1], 'breath')


class ResultLogTest(unittest.TestCase):
    def finished(self, kind, status):
        # rclpy を初期化せずに on_result だけを試すため、__init__ を通さずに作る。
        node = SleepExpression.__new__(SleepExpression)
        node.motion_kind = kind
        node.sleeping = True
        node.awake_pose = node.sleep_center = [0.] * 7
        node.blocked = False
        node.goal_handle = object()
        node.expression_velocity = Mock()
        node.now = lambda: 10.
        node.get_logger = Mock(return_value=Mock())
        result = SimpleNamespace(status=status, result=SimpleNamespace(
            error_code=FollowJointTrajectory.Result.SUCCESSFUL, error_string=''))
        future = SimpleNamespace(result=lambda: result)
        SleepExpression.on_result(node, future)
        return node

    def test_return_to_pose_before_sleep_is_logged(self):
        node = self.finished('waking', GoalStatus.STATUS_SUCCEEDED)
        self.assertFalse(node.sleeping)
        node.get_logger().info.assert_called_once_with('睡眠前の姿勢に戻りました')

    def test_breath_end_publishes_exhaled(self):
        node = SleepExpression.__new__(SleepExpression)
        node.breath = Mock()
        node.motion_kind = 'breath'
        with unittest.mock.patch.object(SleepExpression.__mro__[1], 'on_result'):
            node.sleeping = True
            SleepExpression.on_result(node, SimpleNamespace(result=lambda: SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(
                    error_code=FollowJointTrajectory.Result.SUCCESSFUL))))
        self.assertEqual(node.breath.publish.call_args.args[0].data, 0.)
        self.assertTrue(node.sleeping)

    def test_breath_feedback_publishes_fill_not_expression_velocity(self):
        node = SleepExpression.__new__(SleepExpression)
        node.breath, node.expression_velocity = Mock(), Mock()
        node.motion_kind, node.motion_start = 'breath', 10.
        node.now = lambda: 10. + .1 + BREATH_INHALE
        SleepExpression.on_feedback(node, None)
        self.assertAlmostEqual(node.breath.publish.call_args.args[0].data, 1.)
        node.expression_velocity.publish.assert_not_called()

    def test_aborted_return_is_not_logged_as_reached(self):
        node = self.finished('waking', GoalStatus.STATUS_ABORTED)
        node.get_logger().info.assert_not_called()
        self.assertTrue(node.blocked)


class SleepStateInputTest(unittest.TestCase):
    def make_node(self):
        return SimpleNamespace(
            now=lambda: 10., sleep_state=None, state_stamp=None, blocked=True,
            sleepiness=0., sleep_stamp=None, joint_stamp=10., get_logger=Mock(),
        )

    def test_only_awake_clears_failure_block(self):
        node = self.make_node()
        for state in ('drowsy', 'asleep'):
            SleepExpression.on_sleep_state(node, String(data=state))
            self.assertTrue(node.blocked)
        SleepExpression.on_drowsiness(node, Float32(data=0.1))  # 眠気が低いだけでは解除しない
        self.assertTrue(node.blocked)
        SleepExpression.on_sleep_state(node, String(data='awake'))
        self.assertFalse(node.blocked)

    def test_unknown_state_is_ignored(self):
        node = self.make_node()
        SleepExpression.on_sleep_state(node, String(data='sleepy'))
        self.assertIsNone(node.sleep_state)
        self.assertIsNone(node.state_stamp)

    def test_state_must_be_fresh(self):
        node = self.make_node()
        SleepExpression.on_drowsiness(node, Float32(data=0.5))
        self.assertFalse(SleepExpression.inputs_fresh(node, 10.))  # /sleep_state 未受信
        SleepExpression.on_sleep_state(node, String(data='drowsy'))
        self.assertTrue(SleepExpression.inputs_fresh(node, 10.5))
        self.assertFalse(SleepExpression.inputs_fresh(node, 11.))


if __name__ == '__main__':
    unittest.main()
