"""A Velodyne pcap file to PointCloud2: velodyne_driver reads it once, at its own pace,
and velodyne_pointcloud turns packets into clouds.

Arguments come from velodyne_pcap.yaml, next to this file; lctk passes every one.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# model -> (driver model, calibration file in velodyne_pointcloud/params)
MODELS = {
    "VLP16": ("VLP16", "VLP16db.yaml"),
    "VLP32C": ("32C", "VeloView-VLP-32C.yaml"),
    "VLS128": ("VLS128", "VLS128.yaml"),
}


def nodes(context):
    value = {
        name: LaunchConfiguration(name).perform(context)
        for name in ("pcap", "model", "sensor", "rpm", "port")
    }
    driver_model, calibration = MODELS[value["model"]]
    sensor = value["sensor"]
    packets = f"/sensing/lidar/{sensor}/velodyne_packets"
    points = f"/sensing/lidar/{sensor}/pointcloud_raw"
    params = FindPackageShare("velodyne_pointcloud").perform(context) + "/params/"
    return [
        Node(
            package="velodyne_driver",
            executable="velodyne_driver_node",
            name=f"{sensor}_velodyne_driver",
            output="log",
            # At the end of a read_once capture the driver logs "end of file
            # reached" at INFO on every poll, hundreds of MB a minute.
            arguments=["--ros-args", "--log-level", "warn"],
            parameters=[
                {
                    "model": driver_model,
                    "rpm": float(value["rpm"]),
                    "frame_id": sensor,
                    "port": int(value["port"]),
                    "pcap": value["pcap"],
                    # Once, at the recorded pace: lctk stops recording when the
                    # output goes quiet after the file ends.
                    "read_once": True,
                    "read_fast": False,
                    "repeat_delay": 0.0,
                    "cut_angle": -0.01,
                    "timestamp_first_packet": False,
                }
            ],
            remappings=[("velodyne_packets", packets)],
        ),
        Node(
            package="velodyne_pointcloud",
            executable="velodyne_transform_node",
            name=f"{sensor}_velodyne_transform",
            output="log",
            parameters=[
                {
                    "model": driver_model,
                    "calibration": params + calibration,
                    "min_range": 0.9,
                    "max_range": 130.0,
                    "view_direction": 0.0,
                    "organize_cloud": False,
                }
            ],
            remappings=[("velodyne_packets", packets), ("velodyne_points", points)],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("pcap"),
            DeclareLaunchArgument("model", choices=list(MODELS)),
            DeclareLaunchArgument("sensor", default_value="lidar"),
            DeclareLaunchArgument("rpm", default_value="600"),
            DeclareLaunchArgument("port", default_value="2368"),
            OpaqueFunction(function=nodes),
        ]
    )
