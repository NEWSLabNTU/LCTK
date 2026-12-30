"""A folder of timestamp-named images to Image + CameraInfo, by lctk_pipelines'
image_folder_publisher. It exits after the last image.

Arguments come from image_folder.yaml, next to this file; lctk passes every one.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    value = {
        name: LaunchConfiguration(name).perform(context)
        for name in ("folder", "camera_info", "sensor", "rate")
    }
    sensor = value["sensor"]
    return [
        Node(
            package="lctk_pipelines",
            executable="image_folder_publisher",
            name=f"{sensor}_images",
            namespace=f"/sensing/camera/{sensor}",
            output="log",
            parameters=[
                {
                    "folder": value["folder"],
                    "camera_info": value["camera_info"],
                    "frame_id": f"{sensor}_optical_frame",
                    "rate": float(value["rate"]),
                }
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("folder"),
            DeclareLaunchArgument("camera_info"),
            DeclareLaunchArgument("sensor", default_value="camera"),
            DeclareLaunchArgument("rate", default_value="1.0"),
            OpaqueFunction(function=nodes),
        ]
    )
