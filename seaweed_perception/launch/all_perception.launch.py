#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import IfCondition

def generate_launch_description():
    calibration_file = os.path.join(
        get_package_share_directory('velodyne_pointcloud'),
        'params',
        'VeloView-VLP-32C.yaml'
    )
    zed_directory = get_package_share_directory("zed_wrapper")

    velodyne_driver = Node(
        package="velodyne_driver",
        executable="velodyne_driver_node",
        name="velodyne_driver",
        output="screen",
        parameters=[
            {"model": "32C"},
            {"device_ip": "192.168.1.201"},
            {"port": 2368},
            {"frame_id": "velodyne"}
        ]
    )

    velodyne_pointcloud = Node(
        package="velodyne_pointcloud",
        executable="velodyne_transform_node",
        name="velodyne_pointcloud",
        output="screen",
        parameters=[
            {"model": "32C"},
            {"calibration": calibration_file},
        ],
    )

    nmea_navsat = Node(
        package="nmea_navsat_driver",
        executable="nmea_serial_driver",
        name="gps_serial_driver",
        output="screen",
        parameters=[  # Change these
            {"port": "/dev/ttyACM0"},
            {"baud": 38400},
        ],
        remappings=[
            ("/fix", "/gps/fix"),
            ("/vel", "/gps/vel"),
            ("/time_reference", "/gps/time_reference"),
        ],
        # arguments=["--ros-args", "--log-level", "debug"],
    )



    #  rtcm_serial = Node(
    #     package="seaweed_perception",
    #     executable="rtcm_serial.py",
    #     name="rtcm_serial_driver",
    #     output="screen",
    #     parameters=[  # change these
    #         {"port": "/dev/ttyTHS1"},
    #         {"baud": 38400},
    #     ],
    #     remappings=[
    #         ("/rtcm/corrections", "/gps/rtcm/corrections"),
    #     ],
    #     # arguments=["--ros-args", "--log-level", "debug"],
    # )


    zed_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([zed_directory, "/launch/zed_camera.launch.py"]),
        launch_arguments={
            "camera_model": "zed2i",
        }.items(),
    )

    static_transform_publisher_node = Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_map_to_odom_publisher",
            arguments=[
                "--x",
                "0",
                "--y",
                "0",
                "--z",
                "0",
                "--roll",
                "0",
                "--pitch",
                "0",
                "--yaw",
                "1.57",
                "--frame-id",
                "map",
                "--child-frame-id",
                "velodyne",
            ],
        )

    return LaunchDescription([velodyne_driver, velodyne_pointcloud, zed_camera_launch, static_transform_publisher_node, nmea_navsat])
