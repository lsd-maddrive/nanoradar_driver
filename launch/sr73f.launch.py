from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = get_package_share_path("nanoradar_driver") / "config" / "sr73f.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=str(config)),
        Node(package="nanoradar_driver", executable="radar_node",
             name="nanoradar_sr73f_driver", parameters=[LaunchConfiguration("params_file")],
             output="screen"),
    ])
