"""Measure live Gazebo ROS feedback using the same TF frames as the handout."""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('label')
    parser.add_argument('output', type=Path)
    parser.add_argument('--expected', nargs=3, type=float)
    parser.add_argument('--comparison', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('lab11_feedback_measurement')
    clock = []
    state = []
    node.create_subscription(Clock, '/clock', lambda msg: clock.append(
        msg.clock.sec + msg.clock.nanosec / 1e9), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', state.append, qos_profile_sensor_data)
    transforms = Buffer()
    listener = TransformListener(transforms, node)
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.15)
            ready = (clock and clock[-1] - clock[0] > .45 and state
                     and transforms.can_transform('world', 'ee_link', rclpy.time.Time()))
            if ready:
                break
        else:
            raise RuntimeError('No advancing simulation clock, fresh joint state or world -> ee_link TF')
        transform = transforms.lookup_transform('world', 'ee_link', rclpy.time.Time()).transform
        t = transform.translation
        measured = [t.x, t.y, t.z]
        joints = dict(zip(state[-1].name, state[-1].position))
        data = {'label': args.label, 'tf_m': measured,
                'joint_rad': [joints[f'joint_{i}'] for i in range(1, 5)],
                'simulation_clock_s': [clock[0], clock[-1]]}
        print(f'{args.label}: world -> ee_link TF = ({t.x:+.6f}, {t.y:+.6f}, {t.z:+.6f}) m')
        positions = ', '.join(f'{angle:+.6f}' for angle in data['joint_rad'])
        print(f'{args.label}: joints [1..4] = [{positions}] rad')
        if args.expected is not None:
            data['expected_m'] = args.expected
            data['error_mm'] = math.dist(measured, args.expected) * 1e3
            print(f'{args.label}: expected {args.expected} m | error {data["error_mm"]:.3f} mm')
        if args.comparison is not None:
            previous = json.loads(args.comparison.read_text())
            data['change_mm'] = math.dist(measured, previous['tf_m']) * 1e3
            data['joint_change_rad'] = max(abs(a - b) for a, b in zip(
                previous['joint_rad'], data['joint_rad']))
            print(f'{args.label}: change after Plan Only = {data["change_mm"]:.3f} mm '
                  f'| max joint change {data["joint_change_rad"]:.6f} rad')
        print(f'Sim clock: {clock[0]:.3f} -> {clock[-1]:.3f} s', flush=True)
        args.output.write_text(json.dumps(data, indent=2) + '\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
