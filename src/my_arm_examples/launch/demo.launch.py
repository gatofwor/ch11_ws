"""Start only the C++ client. Keep simulation.launch.py running."""

from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    desc = Path(share('my_arm_description'))
    cfg = Path(share('my_arm_moveit_config')) / 'config'
    suffix = '_hand' if value('gripper') == 'true' else ''
    model = xacro.process_file(
        str(desc / 'urdf/my_arm.urdf.xacro'), mappings={'gripper': value('gripper')}
    ).toxml()
    params = {
        'use_sim_time': True,
        'target': value('target'),
        'execute': value('execute') == 'true',
        'require_board': value('require_board') == 'true',
        'robot_description': ParameterValue(model, value_type=str),
        'robot_description_semantic': ParameterValue(
            (cfg / f'my_arm{suffix}.srdf').read_text(), value_type=str
        ),
        'robot_description_kinematics': yaml.safe_load((cfg / 'kinematics.yaml').read_text()),
        'robot_description_planning': yaml.safe_load(
            (cfg / f'joint_limits{suffix}.yaml').read_text()
        ),
    }
    return [
        Node(package='my_arm_examples', executable='arm_demo', parameters=[params], output='screen')
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'target', default_value='ready', choices=['home', 'ready', 'left', 'right', 'xyz']
            ),
            *[
                DeclareLaunchArgument(key, default_value='false', choices=['true', 'false'])
                for key in ('execute', 'require_board', 'gripper')
            ],
            OpaqueFunction(function=setup),
        ]
    )
