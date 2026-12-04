from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[
            {
                # TODO: Set to the actual joystick device id
                "device_id": 0,
            }
        ],
    )

    dashboard_node = Node(
        package="seaweed_dashboard",
        executable="dashboard.py",
        name="dashboard_node",
        output="screen",
    )

    zed_rgb_decoder = Node(
        package='image_transport',
        executable='republish',
        name='zed_rgb_decoder',
        parameters=[{
            'in_transport': 'compressed',
            'out_transport': 'raw',
        }],
        remappings=[
            ('in/compressed', '/zed/zed_node/rgb/color/rect/image/compressed'),
            ('out', '/zed/rgb_decoded'),
        ],
        output='screen',
    )

    return LaunchDescription(
        [
            joy_node,
            dashboard_node,
            zed_rgb_decoder
        ]
    )
