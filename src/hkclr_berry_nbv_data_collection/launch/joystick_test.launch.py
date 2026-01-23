from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    joy_config = LaunchConfiguration("joy_config")
    joy_dev = LaunchConfiguration("joy_dev")
    publish_stamped_twist = LaunchConfiguration("publish_stamped_twist")

    teleop_launch = PathJoinSubstitution([
        FindPackageShare("teleop_twist_joy"),
        "launch",
        "teleop-launch.py",
    ])

    include_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(teleop_launch),
        launch_arguments={
            "joy_config": joy_config,
            "joy_dev": joy_dev,
            "publish_stamped_twist": publish_stamped_twist,
        }.items(),
    )

    my_node = Node(
        package="hkclr_berry_nbv_data_collection",
        executable="joystick_testnode.py",  # 这里换成你的 console_scripts 可执行名
        name="joystick_test_node",
        output="screen",
        # parameters=[...],
    )

    return LaunchDescription([
        DeclareLaunchArgument("joy_config", default_value="ps3"),
        DeclareLaunchArgument("joy_dev", default_value="0"),
        DeclareLaunchArgument("publish_stamped_twist", default_value="false"),

        # 把 teleop_twist_joy 输出的 /cmd_vel 改到你需要的 topic
        SetRemap(src="/cmd_vel", dst="rgbd_camera/cmd_vel"),

        include_teleop,
        my_node,
    ])
