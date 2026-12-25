import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('lafvin_rover')
    twist_mux_config = os.path.join(pkg_share, 'config', 'twist_mux.yaml')

    use_mock_cam = LaunchConfiguration('use_mock_cam')
    video_source = LaunchConfiguration('video_source')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_cam',
            default_value='true',
            description='Set false when streaming live from Raspberry Pi 3B+'
        ),
        DeclareLaunchArgument(
            'video_source',
            default_value='0',
            description='Webcam index (0) or path to .mp4 test video'
        ),

        Node(
            package='lafvin_rover',
            executable='mock_pi_cam',
            name='mock_pi_cam',
            condition=IfCondition(use_mock_cam),
            parameters=[{'video_source': ParameterValue(video_source, value_type=str)}],
            output='screen'
        ),

        Node(
            package='lafvin_rover',
            executable='opencv_pd_node',
            name='opencv_pd_node',
            output='screen'
        ),

        Node(
            package='lafvin_rover',
            executable='vlm_supervisor_node',
            name='vlm_supervisor_node',
            output='screen'
        ),

        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[twist_mux_config],
            remappings=[('cmd_vel_out', '/cmd_vel')],
            output='screen'
        ),
    ])
