"""A Seyond (Innovusion) pcap to PointCloud2 through the innovusion driver's pcap mode.

UNTESTED: written against the parameters the installed driver reports, without a
Seyond pcap to play. Arguments come from seyond_pcap.yaml, next to this file.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    value = {
        name: LaunchConfiguration(name).perform(context)
        for name in ("pcap", "sensor", "lidar_name", "udp_port")
    }
    sensor = value["sensor"]
    points = f"/sensing/lidar/{sensor}/pointcloud_raw"
    return [
        Node(
            package="innovusion",
            executable="publisher",
            name=f"{sensor}_seyond",
            output="log",
            parameters=[
                {
                    "lidar_name": value["lidar_name"],
                    "frame_id": sensor,
                    "pcap_file": value["pcap"],
                    "udp_port": int(value["udp_port"]),
                    "file_rewind": 0,  # play once
                    "continue_live": 0,
                    "output_topic": points,
                }
            ],
            remappings=[("iv_points", points)],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("pcap"),
            DeclareLaunchArgument("sensor", default_value="lidar"),
            DeclareLaunchArgument("lidar_name", default_value="falcon"),
            DeclareLaunchArgument("udp_port", default_value="8010"),
            OpaqueFunction(function=nodes),
        ]
    )
