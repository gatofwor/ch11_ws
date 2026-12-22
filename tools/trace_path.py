"""Show the end-effector path from MoveIt's published trajectory in RViz."""

import json
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from moveit_msgs.msg import DisplayTrajectory
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker

from fk import fk


def main():
    destination = Path(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node('ch11_show_end_effector_path')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(Marker, '/ch11/path_preview', qos)

    def show(message):
        for trajectory in message.trajectory:
            joints = trajectory.joint_trajectory
            names = [f'joint_{i}' for i in range(1, 5)]
            if not all(name in joints.joint_names for name in names):
                continue
            order = [joints.joint_names.index(name) for name in names]
            samples = [fk(*(p.positions[i] for i in order)) for p in joints.points]
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.ns = 'ch11'
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = .008
            marker.color.r = .14
            marker.color.g = .84
            marker.color.b = 1.0
            marker.color.a = 1.0
            marker.points = [Point(x=x, y=y, z=z) for x, y, z in samples]
            publisher.publish(marker)
            with destination.open('a') as stream:
                stream.write(json.dumps({'points': len(samples), 'xyz_m': samples}) + '\n')

    node.create_subscription(DisplayTrajectory, '/display_planned_path', show, 10)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
