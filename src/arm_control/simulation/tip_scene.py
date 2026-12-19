#!/usr/bin/env python3
"""シミュレーションの MoveIt にも、実機と同じ先端の箱（板・RealSense・ライト）を登録する。

箱は RViz の MotionPlanning 表示に出る（Gazebo の画面には出ない）。登録できたら終了する。
"""

from pathlib import Path
import sys

from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.node import Node

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hardware_sleep_expression import tip_attachment  # noqa: E402


def tip_scene():
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [tip_attachment()]
    return scene


def main():
    rclpy.init()
    node = Node('tip_scene')
    client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    try:
        while rclpy.ok() and not client.wait_for_service(timeout_sec=2.0):
            node.get_logger().info('MoveIt の準備を待っています', throttle_duration_sec=10.0)
        future = client.call_async(ApplyPlanningScene.Request(scene=tip_scene()))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if future.done() and future.result().success:
            node.get_logger().info('先端の箱を MoveIt に登録しました（RViz に表示されます）')
        else:
            node.get_logger().error('先端の箱を登録できませんでした')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
