"""A video file to Image + CameraInfo: gscam decodes it once, at the file's frame rate.

Arguments come from video.yaml, next to this file; lctk passes every one.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    value = {
        name: LaunchConfiguration(name).perform(context)
        for name in ("video", "camera_info", "sensor", "decode")
    }
    sensor = value["sensor"]
    pipeline = (
        f"filesrc location={value['video']} ! {value['decode']} ! videoconvert "
        "! video/x-raw,format=RGB"
    )
    return [
        Node(
            package="gscam",
            executable="gscam_node",
            name=f"{sensor}_video",
            namespace=f"/sensing/camera/{sensor}",
            output="log",
            parameters=[
                {
                    "gscam_config": pipeline,
                    "camera_name": sensor,
                    "camera_info_url": f"file://{value['camera_info']}",
                    "frame_id": f"{sensor}_optical_frame",
                    # Real-time pacing, once: lctk stops recording when the
                    # output goes quiet after the file ends.
                    "sync_sink": True,
                    "reopen_on_eof": False,
                    "use_gst_timestamps": False,
                    "image_encoding": "rgb8",
                    "use_sensor_data_qos": False,
                }
            ],
            remappings=[
                ("camera/image_raw", "image_raw"),
                ("camera/camera_info", "camera_info"),
                ("camera/image_raw/compressed", "image_raw/compressed"),
                ("camera/image_raw/compressedDepth", "image_raw/compressedDepth"),
                ("camera/image_raw/theora", "image_raw/theora"),
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("video"),
            DeclareLaunchArgument("camera_info"),
            DeclareLaunchArgument("sensor", default_value="camera"),
            DeclareLaunchArgument("decode", default_value="decodebin"),
            OpaqueFunction(function=nodes),
        ]
    )
