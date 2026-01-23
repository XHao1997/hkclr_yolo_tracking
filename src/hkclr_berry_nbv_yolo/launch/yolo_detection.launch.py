import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_name = 'hkclr_berry_nbv_yolo' 
    pkg_share_dir = get_package_share_directory(pkg_name)
    config_file = os.path.join(pkg_share_dir, 'config', 'yolo_detection.yaml')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    yolo_detection_launch = Node(
        package=pkg_name,
        executable='yolo_detect_seg.py',
        name='yolo_detection_node',
        output='screen',
        parameters=[config_file],
    )

    return LaunchDescription([
        declare_use_sim_time,
        yolo_detection_launch,
    ])
