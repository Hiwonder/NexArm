import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get("need_compile", "False") == "True":
        app_path = get_package_share_directory("app")
    else:
        app_path = "/home/ubuntu/ros2_ws/src/app"

    default_play_config = os.path.join(
        app_path,
        "config",
        "plays",
        "scene3_waste_classification.yaml",
    )

    start_arg = DeclareLaunchArgument("start", default_value="false")
    display_arg = DeclareLaunchArgument("display", default_value="false")
    broadcast_arg = DeclareLaunchArgument("broadcast", default_value="false")
    use_scene_pose_arg = DeclareLaunchArgument(
        "use_scene_pose",
        default_value="true",
    )
    play_config_arg = DeclareLaunchArgument(
        "play_config_path",
        default_value=default_play_config,
    )

    sorting_node = Node(
        package="app",
        executable='scene3_object_sorting',
        output="screen",
        parameters=[
            {
                "start": LaunchConfiguration("start"),
                "display": LaunchConfiguration("display"),
                "broadcast": LaunchConfiguration("broadcast"),
                "use_scene_pose": LaunchConfiguration("use_scene_pose"),
                "play_config_path": LaunchConfiguration("play_config_path"),
            }
        ],
    )

    return LaunchDescription(
        [
            start_arg,
            display_arg,
            broadcast_arg,
            use_scene_pose_arg,
            play_config_arg,
            sorting_node,
        ]
    )
