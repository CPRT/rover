import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    other = os.path.join(
        get_package_share_directory("zed_wrapper"), "launch", "zed_camera.launch.py"
    )
    sim_vid = os.path.join(
        get_package_share_directory("computer_vision"),
        "config",
        "HD4K_SN37331432_23-22-35.svo2",
    )
    onnx = os.path.join(
        get_package_share_directory("computer_vision"),
        "config",
        "hammer.onnx",
    )

    camera_model = "zed2i"

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(other),
                launch_arguments={
                    "camera_model": camera_model,
                    "svo_path": sim_vid,
                    "param_overrides": (
                        f"object_detection.custom_onnx_file:={onnx};"
                        f"object_detection.custom_onnx_input_size:=640;"
                        "object_detection.confidence_threshold:=10.0;"
                        "object_detection.class_000.confidence_threshold:=10.0;"
                    ),
                }.items(),
            ),
        ]
    )
