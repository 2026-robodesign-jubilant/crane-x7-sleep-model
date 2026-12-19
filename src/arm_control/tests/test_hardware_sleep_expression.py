"""Hardware gating and trajectory checks without ROS startup or robot access."""

import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from drowsiness_expression import DrowsinessExpression, JOINTS
from hardware_sleep_expression import (TIP_LINK, HardwareSleepExpression, floor_scene,
                                       hardware_breath_cycle, hardware_sleep_cycle,
                                       start_state_issues,
                                       validate_hardware_trajectory)
from sleep_expression import sleep_cycle, sleep_pose


class HardwareGuardTest(unittest.TestCase):
    def node(self):
        return SimpleNamespace(
            enabled=False, model_verified=True, floor_ready=True, now=lambda: 10., sleep_stamp=10.,
            joint_stamp=10., state_stamp=10., pending=False, goal_handle=None, cancel_requested=False,
            arm=Mock(), planner=Mock(), validity=Mock(), blocked=False,
            get_parameter=lambda name: SimpleNamespace(value=True),
            positions=[0.] * 7, bounds=[(-2., 2., 1.)] * 7,
        )

    def test_mount_unknown_never_enables(self):
        node = self.node()
        node.get_parameter = lambda name: SimpleNamespace(value=False)
        response = HardwareSleepExpression.on_enable(node, SetBool.Request(data=True), SetBool.Response())
        self.assertFalse(response.success)
        self.assertFalse(node.enabled)

    def test_enable_requires_hardware_fresh_inputs_and_servers(self):
        for unavailable in ('model_verified', 'floor_ready', 'fresh', 'state', 'server', 'pending'):
            node = self.node()
            if unavailable == 'fresh':
                node.joint_stamp = 8.
            elif unavailable == 'state':
                node.state_stamp = None  # /sleep_state 未受信
            elif unavailable == 'server':
                node.planner.service_is_ready.return_value = False
            elif unavailable == 'pending':
                node.pending = True
            else:
                setattr(node, unavailable, False)
            response = HardwareSleepExpression.on_enable(node, SetBool.Request(data=True), SetBool.Response())
            self.assertFalse(response.success)
            self.assertFalse(node.enabled)
        node = self.node()
        self.assertTrue(HardwareSleepExpression.on_enable(
            node, SetBool.Request(data=True), SetBool.Response()).success)
        self.assertTrue(node.enabled)

    def test_stop_requests_cancellation(self):
        node = self.node()
        node.enabled = True
        node.goal_handle = Mock()
        response = HardwareSleepExpression.on_enable(node, SetBool.Request(data=False), SetBool.Response())
        self.assertTrue(response.success)
        self.assertFalse(node.enabled)
        node.goal_handle.cancel_goal_async.assert_called_once()

    def test_measured_out_of_bounds_is_rejected_before_enable(self):
        node = self.node()
        node.positions[1] = 1.60915
        node.bounds[1] = (-1.6057, 1.6057, 1.)
        response = HardwareSleepExpression.on_enable(node, SetBool.Request(data=True), SetBool.Response())
        self.assertFalse(response.success)
        self.assertFalse(node.enabled)
        self.assertIn('92.198', response.message)
        self.assertEqual(node.positions[1], 1.60915)

    def test_failure_stays_disabled_when_drowsiness_callback_clears_block(self):
        node = HardwareSleepExpression.__new__(HardwareSleepExpression)
        node.__dict__.update(vars(self.node()))
        node.enabled = True
        node.threshold = 0.6
        node.get_logger = Mock()
        HardwareSleepExpression.fail(node, RuntimeError('plan failed'))
        self.assertFalse(node.enabled)
        self.assertTrue(node.blocked)
        from std_msgs.msg import Float32
        DrowsinessExpression.on_drowsiness(node, Float32(data=0.1))
        self.assertFalse(node.blocked)
        self.assertFalse(node.enabled)

    def test_start_state_diagnostics_preserve_measurements(self):
        node = self.node()
        self.assertEqual(start_state_issues(node.positions, node.bounds), [])
        self.assertTrue(start_state_issues(None, node.bounds))
        node.positions[1] = float('nan')
        self.assertIn(JOINTS[1], start_state_issues(node.positions, node.bounds)[0])

    def test_simulator_entry_point_still_rejects_real_model(self):
        for entry_point in (DrowsinessExpression, HardwareSleepExpression):
            for plugin in ('gz_ros2_control/GazeboSimSystem',
                           'crane_x7_hardware/CraneX7Hardware', 'mock_components/GenericSystem'):
                node = SimpleNamespace(HARDWARE_PLUGIN=entry_point.HARDWARE_PLUGIN, get_logger=Mock())
                xml = f'<robot><ros2_control><hardware><plugin>{plugin}</plugin></hardware></ros2_control>'
                xml += f'<joint name="{JOINTS[1]}"><limit lower="-2" upper="2" velocity="1"/></joint></robot>'
                DrowsinessExpression.on_description(node, String(data=xml))
                self.assertEqual(node.model_verified, plugin == entry_point.HARDWARE_PLUGIN)


class HardwareTrajectoryTest(unittest.TestCase):
    def measured_sleep_pose(self):
        # 2026-11-02 の実機で、睡眠姿勢（当時は肩10°・肘−120°・手首−70°）を保持していたときの実測。
        # 目標とのずれ（肘が約−4.6°垂れる）を、今の睡眠姿勢に足して使う。
        measured = [-0.007669903939428206, 0.16873788666742054, 0.0015339807878856412,
                    -2.1751847572218392, -0.0015339807878856412, -1.2241166687327416,
                    0.006135923151542565]
        target_then = [0., math.radians(10), 0., math.radians(-120), 0., math.radians(-70), 0.]
        now = sleep_pose([measured[0]] + [0.] * 6)
        return [now[i] + measured[i] - (measured[0] if i == 0 else target_then[i]) for i in range(7)]

    def test_measured_elbow_offset_starts_continuously_without_moving_center(self):
        current = self.measured_sleep_pose()
        center = sleep_pose(current)
        original_center = list(center)
        bounds = [(-math.pi, math.pi, 1.)] * 7
        old = JointTrajectory(joint_names=JOINTS,
                              points=sleep_cycle(center, math.radians(3), 6., bounds))
        with self.assertRaisesRegex(ValueError, JOINTS[3]):
            validate_hardware_trajectory(old, current, bounds)
        points = hardware_sleep_cycle(current, center, math.radians(3), 6., bounds)
        trajectory = JointTrajectory(joint_names=JOINTS, points=points)
        validate_hardware_trajectory(trajectory, current, bounds)
        for measured, first in zip(current, points[0].positions):
            self.assertAlmostEqual(first, measured)
        self.assertEqual(list(points[0].velocities), [0.] * 7)
        self.assertEqual(list(points[-1].velocities), [0.] * 7)
        self.assertEqual(list(points[-1].positions), center)
        self.assertEqual(center, original_center)
        nominal = sleep_cycle(center, math.radians(3), 6., bounds)
        for corrected, reference in zip(points[60:], nominal[60:]):
            self.assertEqual(list(corrected.positions), list(reference.positions))
            self.assertEqual(list(corrected.velocities), list(reference.velocities))

    def test_breath_starts_from_measured_elbow_sag(self):
        # 2026-11-30 の実測と同じ肘の垂れ（−5.16°）から呼吸を始める。
        center = sleep_pose([0.] * 7)
        current = list(center)
        current[3] += math.radians(-5.16)
        bounds = [(-2.7, 2.7, 4.8)] * 7
        points = hardware_breath_cycle(current, center, bounds)
        validate_hardware_trajectory(JointTrajectory(joint_names=JOINTS, points=points),
                                     current, bounds)
        self.assertAlmostEqual(points[0].positions[3], current[3])
        self.assertEqual(list(points[-1].positions), center)
        self.assertLess(max(abs(p.velocities[3]) for p in points), .05)

    def test_large_tracking_error_does_not_get_blended(self):
        current = [0.] * 7
        current[3] = math.radians(-9)
        with self.assertRaisesRegex(ValueError, '8°'):
            hardware_sleep_cycle(current, [0.] * 7, math.radians(3), 6.,
                                 [(-math.pi, math.pi, 1.)] * 7)

    def test_elbow_sag_measured_on_2026_11_30_connects(self):
        # 2回目の揺れの前に停止したときの実測（肘は目標-120°に対して-125.16°）。
        center = sleep_pose([math.radians(-12.22)] + [0.] * 5 + [math.radians(-121.38)])
        current = list(center)
        current[1] += math.radians(-0.68)
        current[3] += math.radians(-5.16)
        current[5] += math.radians(0.30)
        bounds = [(-2.7, 2.7, 4.8)] * 7
        points = hardware_sleep_cycle(current, center, math.radians(3), 6., bounds)
        validate_hardware_trajectory(JointTrajectory(joint_names=JOINTS, points=points),
                                     current, bounds)
        self.assertAlmostEqual(points[0].positions[3], current[3])
        self.assertEqual(list(points[-1].positions), center)

    def test_corrected_path_limits_and_speed_are_checked(self):
        # 周期2秒では、沈む間に上がる手首と、まだ残る手首の補正が重なり、
        # 補正前（a）も睡眠動作だけ（a）も上限内なのに、合計が約3.2°まで上がる。
        a = math.radians(3)
        current = [0.] * 7
        current[5] = a
        bounds = [(-1., 1., 1.)] * 7
        bounds[5] = (-1., a + 0.001, 1.)
        with self.assertRaisesRegex(ValueError, '接続区間が可動域'):
            hardware_sleep_cycle(current, [0.] * 7, a, 2., bounds)
        with self.assertRaisesRegex(ValueError, '速度'):
            hardware_sleep_cycle([0.] * 7, [0.] * 7, math.radians(10), 2.,
                                 [(-1., 1., 1.)] * 7)

    def test_floor_geometry_and_invalid_height(self):
        scene = floor_scene(-0.01)
        floor = scene.world.collision_objects[0]
        self.assertEqual(floor.header.frame_id, 'base_link')
        self.assertAlmostEqual(floor.primitive_poses[0].position.z +
                               floor.primitives[0].dimensions[2] / 2, -0.01)
        for invalid in (float('nan'), 0.1, -1.):
            with self.assertRaises(ValueError):
                floor_scene(invalid)

    def test_tip_attachment_covers_camera_and_light(self):
        scene = floor_scene(-0.01)
        self.assertTrue(scene.robot_state.is_diff)
        box, = scene.robot_state.attached_collision_objects
        self.assertEqual(box.link_name, TIP_LINK)
        self.assertEqual(box.object.header.frame_id, TIP_LINK)
        self.assertIn(TIP_LINK, box.touch_links)
        low, high = [9.] * 3, [-9.] * 3
        for shape, pose in zip(box.object.primitives, box.object.primitive_poses):
            for i, c in enumerate((pose.position.x, pose.position.y, pose.position.z)):
                low[i] = min(low[i], c - shape.dimensions[i] / 2)
                high[i] = max(high[i], c + shape.dimensions[i] / 2)
        # RealSense とライトを結ぶ向きは x。−x 側は RealSense（本体の外側の面が 57 mm）、
        # +x 側はライト（蝶番 37.5 mm から腕とライトで約 10 cm）。
        self.assertLessEqual(low[0], -0.067)
        self.assertGreater(low[0], -0.10)        # RealSense 側は実寸に近い（以前は 15 cm）
        self.assertGreaterEqual(high[0], 0.14)
        self.assertLessEqual(low[1], -0.08)      # RealSense の長さと USB プラグが横へ出る分
        self.assertGreaterEqual(high[1], 0.08)
        self.assertGreaterEqual(high[2], 0.12)   # ライトを前へ倒した分
        # グリッパーと指は箱にしない（公式モデルの形で判定する）。軸の真上を覆う箱は板だけ。
        over_axis = [shape.dimensions[2] for shape, pose in zip(box.object.primitives, box.object.primitive_poses)
                     if abs(pose.position.x) < shape.dimensions[0] / 2]
        self.assertEqual(over_axis, [0.012])

    def trajectory(self):
        return JointTrajectory(joint_names=JOINTS, points=[
            JointTrajectoryPoint(positions=[0.] * 7, velocities=[0.] * 7),
            JointTrajectoryPoint(positions=[0.1] * 7, velocities=[0.1] * 7,
                                 time_from_start=Duration(sec=2)),
        ])

    def test_valid_slow_plan(self):
        validate_hardware_trajectory(self.trajectory(), [0.] * 7, [(-1., 1., 1.)] * 7)

    def test_invalid_plan_is_rejected(self):
        plan = self.trajectory()
        variants = []
        for mutate in (
            lambda p: p.joint_names.reverse(),
            lambda p: setattr(p.points[1], 'positions', [float('nan')] * 7),
            lambda p: setattr(p.points[1], 'velocities', [float('nan')] * 7),
            lambda p: setattr(p.points[1], 'velocities', [0.3] * 7),
            lambda p: setattr(p.points[1], 'positions', [2.] * 7),
            lambda p: setattr(p.points[1], 'time_from_start', Duration()),
            lambda p: setattr(p.points[1], 'time_from_start', Duration(nanosec=1)),
            lambda p: setattr(p.points[0], 'positions', [0.1] * 7),
        ):
            changed = copy.deepcopy(plan)
            mutate(changed)
            variants.append(changed)
        for changed in variants:
            with self.subTest(plan=changed):
                with self.assertRaises(ValueError):
                    validate_hardware_trajectory(changed, [0.] * 7, [(-1., 1., 1.)] * 7)


if __name__ == '__main__':
    unittest.main()
