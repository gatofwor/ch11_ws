#!/usr/bin/env python3
"""Empty hand only. Both coordinates are in metres."""

import rclpy
from arm_trajectory_client import ArmTrajectoryClient


class Fingers(ArmTrajectoryClient):
    joints = ['left_finger_joint', 'right_finger_joint']
    bounds = [(0.0, 0.03)] * 2
    controller = 'gripper_controller'


def main():
    rclpy.init()
    node = Fingers()
    try:
        for width in (0.025, 0.0):
            node.get_logger().info(f'单指位移 {width} m')
            if not node.move_to_joints([width, width], 2):
                return 1
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
