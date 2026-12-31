#!/usr/bin/env python3
"""睡眠表現を、チームの BT（manipulator_BehaviorTreeController）から呼ぶスキル sleep_motion にしたもの。

木からは <RunSkill action_name="sleep_motion"/> で呼ぶ（アームを使うので resource は既定の arm）。
動作の中身（うとうと・呼吸・起きたら元の姿勢へ戻る、実機の安全確認）は hardware_sleep_expression.py と同じ。
違うのは、BT に呼ばれている間だけ動くこと（hardware_sleep_expression は ~/enable で有効にしたあと、
/sleep_state の変化で動き続ける）。

  呼ばれたとき awake なら、何もせずに成功
  drowsy・asleep なら、そのときの姿勢を覚えて頭を下げ、うとうと・呼吸をする
  成功: /sleep_state が awake に戻り、覚えた姿勢へ戻り終えた
  失敗: 計画・衝突確認・軌道の実行に失敗した、/joint_states・/drowsiness・/sleep_state が
        input_timeout 秒より長く途切れた、開始の条件（~/enable と同じ確認）がそろわない
  取り消し: 送っている FollowJointTrajectory の goal を取り消して、その場で止まる（元の姿勢へは戻らない）

hardware_sleep_expression.py と同時に起動しない（同じアームを動かす）。~/enable の口は残るが、
このノードでは受け付けない。
"""

import time

from manipulator_bt_py import SkillServer
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from hardware_sleep_expression import HardwareSleepExpression
from sleep_expression import SleepExpression


class SleepMotionServer(HardwareSleepExpression):
    def __init__(self):
        super().__init__(node_name='sleep_motion_server')
        # 動かす相手の ros2_control のプラグイン。モックの腕で試すときは mock_components/GenericSystem
        self.declare_parameter('hardware_plugin', HardwareSleepExpression.HARDWARE_PLUGIN)
        self.HARDWARE_PLUGIN = self.get_parameter('hardware_plugin').value
        # 入力（/joint_states・/drowsiness・/sleep_state）がこれより長く途切れたら失敗 [s]
        self.declare_parameter('input_timeout', 3.0)
        # MoveIt の計画の場面に足すもの。move_group は他のスキルと共有なので、
        # 床（floor_top）が他のスキルの動き（紙に押し付けるなど）を妨げるときは false にする
        self.declare_parameter('add_floor', True)
        self.declare_parameter('add_tip_boxes', True)
        if not self.get_parameter('add_floor').value:
            self.floor.world.collision_objects = []
        # 先端の箱と重なってよいリンクを足す。URDF に D435 が入っている（use_d435:=true）と、
        # camera_link が箱の中にあり、どの姿勢も「衝突している」になる
        self.declare_parameter('extra_touch_links', Parameter.Type.STRING_ARRAY)
        extra = list(self.get_parameter('extra_touch_links').value or [])
        for box in self.floor.robot_state.attached_collision_objects:
            box.touch_links.extend(extra)
        if not self.get_parameter('add_tip_boxes').value:
            self.floor.robot_state.attached_collision_objects = []
        if not (self.floor.world.collision_objects or self.floor.robot_state.attached_collision_objects):
            self.floor_ready = True
        # 起動したときに待機姿勢へ動く処理は、スキル版では行わない（BT に呼ばれたときだけ動く）
        self.startup_attempted = True
        self.running = False
        self.outcome = None          # run の結果（True / False）。update で決める
        self.motion_failed = False
        self.fresh_since = 0.0
        SkillServer(self, 'sleep_motion', self.run, self.stop)

    # --- スキル -----------------------------------------------------------------
    def run(self, context):
        timeout = self.get_parameter('input_timeout').value
        context.feedback('入力を待っている')
        deadline = time.monotonic() + timeout
        while not SleepExpression.inputs_fresh(self, self.now()):
            if context.canceled():
                return False
            if time.monotonic() > deadline:
                self.get_logger().error('/joint_states・/drowsiness・/sleep_state が届きません')
                return False
            time.sleep(0.05)
        if self.sleep_state == 'awake':
            self.get_logger().info('起きているので、何もせずに終わります')
            return True

        # 前回の表現の記憶を捨てる（BT の外で、ほかのスキルがアームを動かしている）
        self.sleeping = False
        self.awake_pose = self.sleep_center = None
        self.motion_kind = None
        self.outcome = None
        self.motion_failed = False
        self.fresh_since = self.now()
        self.running = True
        try:
            # 開始の条件は ~/enable と同じ。そろうまで input_timeout 秒待つ
            while True:
                response = HardwareSleepExpression.on_enable(
                    self, SetBool.Request(data=True), SetBool.Response())
                if response.success:
                    break
                if context.canceled():
                    return False
                if time.monotonic() > deadline + timeout:
                    self.get_logger().error(response.message)
                    return False
                time.sleep(0.1)
            self.get_logger().info('睡眠表現を始めます')
            shown = None
            while rclpy.ok():
                if context.canceled():
                    self.wait_stopped()
                    return False
                if self.outcome is not None:
                    return self.outcome
                state = f'{self.sleep_state}・{self.motion_kind or "-"}'
                if state != shown:
                    context.feedback(state)
                    shown = state
                time.sleep(0.05)
            return False
        finally:
            self.running = False
            self.disable()

    def stop(self):
        self.disable()

    def disable(self):
        # 有効をやめ、送っている goal を取り消す。何度呼んでもよい
        HardwareSleepExpression.on_enable(self, SetBool.Request(data=False), SetBool.Response())

    def wait_stopped(self, timeout=3.0):
        deadline = time.monotonic() + timeout
        while (self.pending or self.goal_handle is not None) and time.monotonic() < deadline:
            time.sleep(0.05)

    # --- 元の表現の流れに、終わりの判定を足す ----------------------------------------
    def update(self):
        super().update()
        if not self.running or self.outcome is not None:
            return
        now = self.now()
        if self.motion_failed:
            self.outcome = False
        elif not SleepExpression.inputs_fresh(self, now):
            if now - self.fresh_since > self.get_parameter('input_timeout').value:
                self.get_logger().error('入力が途切れたので止めます')
                self.outcome = False
        else:
            self.fresh_since = now
            # 起きて、元の姿勢へ戻り終えた（動作中・計画中でない）
            if (self.sleep_state == 'awake' and not self.sleeping and not self.pending
                    and self.goal_handle is None):
                self.get_logger().info('起きました')
                self.outcome = True

    def fail(self, error):
        super().fail(error)
        if self.running:
            self.motion_failed = True

    def on_result(self, future):
        stopping = self.cancel_requested or not self.enabled
        super().on_result(future)
        if self.running and self.blocked and not stopping:
            self.motion_failed = True

    def on_enable(self, request, response):
        response.success = False
        response.message = 'sleep_motion_server は BT のスキル sleep_motion から動かします'
        return response


def main():
    # Ctrl+C後にもキャンセルと表現フラグ解除を配信できるようにする。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SleepMotionServer()
    # BT からの取り消しを、動作中にも受け取るため複数スレッドで回す
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.enabled = False
        if rclpy.ok():
            if node.goal_handle is not None:
                future = node.goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, future, executor=executor, timeout_sec=1.0)
            node.expression.publish(Bool(data=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
