"""Read the controller manager directly, independent of the cached ROS graph."""

import argparse
import time

from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
import rclpy
from rclpy.action import ActionClient


def request(node, service, name):
    client = node.create_client(service, name)
    if not client.wait_for_service(timeout_sec=12):
        raise TimeoutError(name)
    future = client.call_async(service.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=7)
    if not future.done():
        raise TimeoutError(name)
    return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--all', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('ch11_controller_evidence')
    try:
        required = {'joint_state_broadcaster', 'arm_controller'}
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            answer = request(node, ListControllers, '/controller_manager/list_controllers')
            if required <= {c.name for c in answer.controller if c.state == 'active'}:
                break
            time.sleep(.4)
        else:
            raise RuntimeError('The two base controllers did not become active')
        for c in answer.controller:
            print(f'{c.name:27} {c.state:8} {c.type}', flush=True)
        if args.all:
            h = request(node, ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces')
            claimed = {s.name for s in h.command_interfaces if s.is_claimed and s.is_available}
            for joint in (f'joint_{i}/position' for i in range(1, 5)):
                if joint not in claimed:
                    raise RuntimeError(f'Expected a claimed position interface: {joint}')
                print(f'{joint} [available] [claimed]', flush=True)
            action = '/arm_controller/follow_joint_trajectory'
            ac = ActionClient(node, FollowJointTrajectory, action)
            if not ac.wait_for_server(timeout_sec=10):
                raise RuntimeError(f'No action server for {action}')
            print(f'{action} [control_msgs/action/FollowJointTrajectory]', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
