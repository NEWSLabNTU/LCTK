from glob import glob

from setuptools import setup

package_name = "lctk_pipelines"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Descriptors and their launch files side by side: lctk finds a pipeline
        # as share/<package>/pipelines/<name>.yaml and its launch file next to it.
        (
            "share/" + package_name + "/pipelines",
            sorted(glob("pipelines/*.yaml") + glob("pipelines/*.launch.py")),
        ),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="NEWSLAB NTU",
    maintainer_email="lctk@ntu.edu.tw",
    description="Example LCTK pipelines: raw files to sensor topics",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "image_folder_publisher = lctk_pipelines.image_folder:main",
        ]
    },
)
