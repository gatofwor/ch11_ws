#!/usr/bin/env python3
"""Write the tabletop and optional SDF panel into move_group's planning scene."""

import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


def box(name, xyz, size):
    obj = CollisionObject()
    obj.header.frame_id = 'world'
    obj.id = name
    obj.operation = CollisionObject.ADD
    obj.pose.orientation.w = 1.0
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = xyz
    pose.orientation.w = 1.0
    shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)
    obj.primitives = [shape]
    obj.primitive_poses = [pose]
    return obj


def main():
    rclpy.init()
    node = rclpy.create_node('load_arm_scene')
    try:
        board = node.declare_parameter('board', False).value
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        objects = req.scene.world.collision_objects
        # Keep a 1 mm gap below the stationary base to avoid contact at zero.
        objects.append(box('table', [0.0, 0.0, -0.026], [2.0, 2.0, 0.05]))
        if board:
            path = Path(get_package_share_directory('my_arm_moveit_config')) / 'config/board.sdf'
            link = ET.parse(path).find('model/link')
            pose = list(map(float, link.findtext('pose').split()))
            size = list(map(float, link.findtext('collision/geometry/box/size').split()))
            if pose[3:] != [0.0] * 3:
                raise ValueError('Only axis-aligned boards are supported')
            objects.append(box('board', pose[:3], size))
        client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not client.wait_for_service(timeout_sec=60.0):
            raise RuntimeError('move_group scene service unavailable')
        job = client.call_async(req)
        rclpy.spin_until_future_complete(node, job, timeout_sec=10.0)
        if not job.done() or not job.result().success:
            raise RuntimeError('Scene update failed. Do not execute.')
        node.get_logger().info('Scene ready: ' + ', '.join(o.id for o in objects))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
