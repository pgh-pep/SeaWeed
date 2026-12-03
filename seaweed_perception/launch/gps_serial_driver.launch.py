# f9p_launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    perception_path = get_package_share_directory("seaweed_perception")

    port_arg = DeclareLaunchArgument('port', default_value='/dev/ttyACM0')
    rtcm_topic_arg = DeclareLaunchArgument('rtcm_topic', default_value='/rtcm')

    port = LaunchConfiguration('port')
    rtcm_topic = LaunchConfiguration('rtcm_topic')

    rtcm_serial_node = Node(
        package='seaweed_perception',
        executable='rtcm_serial.py',
        name='f9p_rtk',
        output='screen',
        parameters=[{
            'port': port,
            'baud': 38400,
            'frame_id': 'gps',
            'rtcm_topic': rtcm_topic,
            'rate_hz': 5.0,
            'configure': True,
            'disable_nmea': True,
        }],
        # remappings=[('fix', '/gps/fix')],
        respawn=True,
        respawn_delay=2.0,
    )

    return LaunchDescription([
        port_arg, rtcm_topic_arg, rtcm_serial_node
    ])

    # return LaunchDescription([
    #     DeclareLaunchArgument(
    #         'params_file',
    #         default_value=os.path.join(perception_path, "config", "f9p_config.yaml"),
    #         description='Path to the ublox_gps params YAML',
    #     ),

    #     Node(
    #         package='ublox_gps',
    #         executable='ublox_gps_node',
    #         name='ublox_gps_node',
    #         output='screen',
    #         parameters=[params_file],
    #         # Uncomment if your corrections are published somewhere other than /rtcm:
    #         # remappings=[('/rtcm', '/my_corrections')],
    #     ),
    # ])