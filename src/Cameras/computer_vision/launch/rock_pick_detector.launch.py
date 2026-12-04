from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="computer_vision",
                executable="rock_pick_detector_node",
                name="rock_pick_detector_node",
                output="screen",
            )
        ]
    )
