from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("nhs_sentry_serial")
    config_file = os.path.join(package_share, "config", "serial.yaml")

    return LaunchDescription([
        Node(
            package="nhs_sentry_serial",
            executable="nhs_sentry_serial_node",
            name="nhs_sentry_serial_node",
            output="screen",
            parameters=[config_file],
        )
    ])
