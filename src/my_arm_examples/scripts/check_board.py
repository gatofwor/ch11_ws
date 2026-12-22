#!/usr/bin/env python3
"""Ask move_group about three states without commanding motion."""

from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.srv import GetStateValidity


def main():
    rclpy.init()
    node = rclpy.create_node('check_board')
    try:
        path = Path(get_package_share_directory('my_arm_moveit_config')) / 'config/my_arm.srdf'
        srdf = ET.parse(path)
        names = [f'joint_{i}' for i in range(1, 5)]

        def joints(name):
            state = srdf.find(f"group_state[@name='{name}']")
            return [float(state.find(f"joint[@name='{j}']").get('value')) for j in names]

        a, b = joints('left'), joints('right')
        mid = [(x + y) / 2 for x, y in zip(a, b)]
        client = node.create_client(GetStateValidity, '/check_state_validity')
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('Check move_group and /check_state_validity')
        ok = True
        for label, q in [('left', a), ('mid', mid), ('right', b)]:
            req = GetStateValidity.Request()
            req.group_name = 'arm'
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = names
            req.robot_state.joint_state.position = q
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if not future.done():
                raise RuntimeError('State check timed out')
            answer = future.result()
            pairs = [(c.contact_body_1, c.contact_body_2) for c in answer.contacts]
            print(f'{label}: valid={answer.valid}, contacts={pairs}')
            if label == 'mid':
                ok &= not answer.valid and any('board' in pair for pair in pairs)
            else:
                ok &= answer.valid
        if not ok:
            raise RuntimeError(
                'Unexpected scene. Check the board and start state before execution.'
            )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
