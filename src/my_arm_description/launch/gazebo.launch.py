from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    hand = LaunchConfiguration('gripper').perform(context)
    base = Path(share('my_arm_description'))
    urdf = xacro.process_file(
        str(base / 'urdf/my_arm.urdf.xacro'), mappings={'gripper': hand}
    ).toxml()
    server = LaunchConfiguration('server_only').perform(context) == 'true'
    flags = '-s -r' if server else '-r'
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': f'{flags} -v 2 empty.sdf'}.items(),
    )
    clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen',
    )
    state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'use_sim_time': True, 'robot_description': ParameterValue(urdf, value_type=str)}
        ],
    )
    robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-name', 'my_arm', '-topic', 'robot_description'],
    )
    chain = [robot]
    names = ['joint_state_broadcaster', 'arm_controller']
    if hand == 'true':
        names.append('gripper_controller')
    for name in names:
        chain.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[name, '--controller-manager-timeout', '90'],
                output='screen',
            )
        )
    handlers = [
        RegisterEventHandler(OnProcessExit(target_action=a, on_exit=[b]))
        for a, b in zip(chain, chain[1:])
    ]
    return [gz, clock, state, *handlers, robot]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('gripper', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('server_only', default_value='false', choices=['true', 'false']),
            OpaqueFunction(function=setup),
        ]
    )
