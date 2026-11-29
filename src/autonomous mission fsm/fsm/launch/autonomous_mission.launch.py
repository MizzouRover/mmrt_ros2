from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_mock_feed = LaunchConfiguration('use_mock_feed')
    port = LaunchConfiguration('foxglove_port')

    return LaunchDescription([
        DeclareLaunchArgument(
            #Turn this to false if you're planning on restarting it a bunch so you can manually run the file
            'use_mock_feed',
            default_value='true',
            description='Start the mock navigation telemetry feed',
        ),
        DeclareLaunchArgument(
            'foxglove_port',
            default_value='8765',
            description='WebSocket port for the Foxglove bridge',
        ),
        Node(
            package='fsm',
            executable='nav_state_machine',
            name='nav_state_machine',
            output='screen',
        ),
        # this doesn't work yet because of package shenanigans
        # Node(
        #     package='fsm',
        #     executable='state_machine_ui',
        #     name='state_machine_ui',
        #     output='screen',
        # ),
        Node(
            package='fsm',
            executable='mock_nav_feed',
            name='mock_nav_feed',
            output='screen',
            condition=IfCondition(use_mock_feed),
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{'port': port}],
        ),
    ])
