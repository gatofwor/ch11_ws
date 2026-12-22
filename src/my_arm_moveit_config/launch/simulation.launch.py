from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    hand, board, rviz = [
        LaunchConfiguration(key).perform(context) for key in ('gripper', 'board', 'rviz')
    ]
    suffix = '_hand' if hand == 'true' else ''
    desc = Path(share('my_arm_description'))
    cfg = Path(share('my_arm_moveit_config')) / 'config'

    def load(name):
        return yaml.safe_load((cfg / (name + '.yaml')).read_text())

    model = xacro.process_file(
        str(desc / 'urdf/my_arm.urdf.xacro'), mappings={'gripper': hand}
    ).toxml()
    common = {
        'use_sim_time': True,
        'robot_description': ParameterValue(model, value_type=str),
        'robot_description_semantic': ParameterValue(
            (cfg / f'my_arm{suffix}.srdf').read_text(), value_type=str
        ),
        'robot_description_kinematics': load('kinematics'),
        'robot_description_planning': load('joint_limits' + suffix),
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': load('ompl_planning'),
    }
    options = dict(
        allow_trajectory_execution=True,
        publish_planning_scene=True,
        publish_geometry_updates=True,
        publish_state_updates=True,
        publish_transforms_updates=True,
        publish_robot_description_semantic=True,
    )
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(desc / 'launch/gazebo.launch.py')),
            launch_arguments={'gripper': hand, 'server_only': LaunchConfiguration('server_only')}.items(),
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[common, options, load('moveit_controllers' + suffix)],
        ),
        Node(
            package='my_arm_moveit_config',
            executable='scene.py',
            output='screen',
            parameters=[{'board': board == 'true'}],
        ),
    ]
    if board == 'true':
        actions.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=['-name', 'board', '-file', str(cfg / 'board.sdf')],
            )
        )
    if rviz == 'true':
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                output='screen',
                arguments=['-d', str(cfg / 'moveit.rviz')],
                parameters=[common],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            *[
                DeclareLaunchArgument(name, default_value=value, choices=['true', 'false'])
                for name, value in [('gripper', 'false'), ('board', 'false'), ('rviz', 'true'), ('server_only', 'false')]
            ],
            OpaqueFunction(function=setup),
        ]
    )
