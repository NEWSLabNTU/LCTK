"""A Velodyne pcap and a video file, played together by the two pipelines they combine.

Arguments come from pcap_avi.yaml, next to this file; lctk passes every one. The
included launch files are lctk_pipelines' own, so a copy of this file in a project's
pipelines/ keeps working without copying them too.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

ARGS = {
    "pcap": None,
    "video": None,
    "camera_info": None,
    "model": "VLP32C",
    "lidar": "lidar",
    "camera": "camera",
    "rpm": "600",
    "port": "2368",
    "decode": "decodebin",
    "fps": "",
}


def _include(name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("lctk_pipelines"), "pipelines", name]
            )
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    arg = {name: LaunchConfiguration(name) for name in ARGS}
    return LaunchDescription(
        [
            *(
                DeclareLaunchArgument(name)
                if default is None
                else DeclareLaunchArgument(name, default_value=default)
                for name, default in ARGS.items()
            ),
            _include(
                "velodyne_pcap.launch.py",
                {
                    "pcap": arg["pcap"],
                    "model": arg["model"],
                    "sensor": arg["lidar"],
                    "rpm": arg["rpm"],
                    "port": arg["port"],
                },
            ),
            _include(
                "video.launch.py",
                {
                    "video": arg["video"],
                    "camera_info": arg["camera_info"],
                    "sensor": arg["camera"],
                    "decode": arg["decode"],
                    "fps": arg["fps"],
                },
            ),
        ]
    )
