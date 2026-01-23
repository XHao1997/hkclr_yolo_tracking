import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_name = 'hkclr_berry_nbv_sim_gazebo'  # 按实际修改
    pkg_share = get_package_share_directory(pkg_name)

    default_world = os.path.join(pkg_share, 'worlds', 'test_scene.sdf')

    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Full path to world SDF file'
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run gz sim headless (server only) if true'
    )

    # Make gz find model:// resources
    models_path = os.path.join(pkg_share, 'models')
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = models_path if not existing else (models_path + os.pathsep + existing)

    set_gz_resource_path = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path)

    # Start Gazebo Sim
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    gz_sim_launch = os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')

    gz_args_gui = [world, ' -r']
    gz_args_headless = [world, ' -r -s']

    start_gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': gz_args_gui, 'on_exit_shutdown': 'true'}.items(),
        condition=UnlessCondition(headless)
    )

    start_gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': gz_args_headless, 'on_exit_shutdown': 'true'}.items(),
        condition=IfCondition(headless)
    )

    # Bridge via YAML
    bridge_yaml = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'config_file': bridge_yaml},
        ],
    )

    control_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_control_service_bridge',
        output='screen',
        arguments=[
            '/world/gz_world/control@ros_gz_interfaces/srv/ControlWorld'
        ],
        remappings=[
            ('/world/gz_world/control', '/reset_world')
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    set_pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_set_pose_service_bridge',
        output='screen',
        arguments=[
            '/world/gz_world/set_pose@ros_gz_interfaces/srv/SetEntityPose'
        ],
        remappings=[
            ('/world/gz_world/set_pose', '/set_rgbd_camera_pose')
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )


    fix_pc_tf_node = Node(
        package=pkg_name,
        executable='fix_pc_tf.py',
        name='fix_pc_tf',
        output='screen',
        remappings=[
            ('/rgbd_camera/points_fixed', '/rgbd_camera/pcd_fixed'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    return LaunchDescription([
        set_gz_resource_path,
        declare_world,
        declare_use_sim_time,
        declare_headless,
        start_gz_gui,
        start_gz_headless,
        bridge,
        control_bridge,
        set_pose_bridge,
        fix_pc_tf_node
    ])
