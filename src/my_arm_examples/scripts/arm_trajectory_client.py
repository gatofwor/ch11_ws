#!/usr/bin/env python3
"""ROS 2 Humble 教学示例。仅用于已验证路径的空场仿真，不做避障。"""

import math

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
LIMITS = [3.14, 1.5, 2.0, 1.5]  # 第 11 章模型的对称限位，单位 rad
SEQUENCE = [
    ('准备', [0.0, 0.4, 0.8, 0.3]),
    ('侧向伸展', [0.6, 0.7, 0.9, 0.0]),
    ('归位', [0.0, 0.0, 0.0, 0.0]),
]


class ArmTrajectoryClient(Node):
    joints = JOINTS
    bounds = [(-v, v) for v in LIMITS]
    controller = 'arm_controller'

    def __init__(self):
        super().__init__('arm_trajectory_client')
        self.client = ActionClient(
            self, FollowJointTrajectory, f'/{self.controller}/follow_joint_trajectory'
        )

    def move_to_joints(self, positions, duration_sec=3):
        log = self.get_logger()
        if len(positions) != len(self.joints) or any(
            not math.isfinite(q) or not lower <= q <= upper
            for q, (lower, upper) in zip(positions, self.bounds)
        ):
            log.error('请检查关节数量、位置和限位')
            return False
        if type(duration_sec) is not int or duration_sec <= 0:
            log.error('本例要求运动时间为正整数秒')
            return False
        if not self.client.wait_for_server(timeout_sec=5.0):
            log.error(f'未连接到 {self.controller}，请检查控制器是否 active')
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joints
        point = JointTrajectoryPoint()
        point.positions = [float(q) for q in positions]
        point.time_from_start = Duration(sec=duration_sec)
        goal.trajectory.points = [point]

        sent = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=5.0)
        if not sent.done():
            log.error('目标应答超时，目标可能仍在执行，请检查仿真状态')
            return False
        handle = sent.result()
        if not handle.accepted:
            log.error('控制器拒绝目标')
            return False

        result = handle.get_result_async()
        # 等待按实际时间计，慢速仿真可适当增加等待时间。
        rclpy.spin_until_future_complete(self, result, timeout_sec=duration_sec * 3 + 5.0)
        if not result.done():
            log.error('等待超时，已请求取消。请确认机械臂是否停止')
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=2.0)
            return False

        response = result.result()
        outcome = response.result
        if (
            response.status != GoalStatus.STATUS_SUCCEEDED
            or outcome.error_code != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            log.error(
                f'执行失败 status={response.status}, '
                f'error_code={outcome.error_code}, {outcome.error_string}'
            )
            return False
        log.info('控制器报告执行成功')
        return True


def main():
    rclpy.init()
    node = ArmTrajectoryClient()
    try:
        for name, angles in SEQUENCE:
            node.get_logger().info(f'发送关节目标 {name}，单位 rad，{angles}')
            if not node.move_to_joints(angles):
                node.get_logger().error('停止后续序列')
                return 1
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
