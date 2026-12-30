from setuptools import setup

package_name = "lctk_project"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # On PATH (colcon adds an install's bin/), so `lctk` works from any
        # directory once the workspace is sourced.
        ("bin", ["scripts/lctk"]),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="NEWSLAB NTU",
    maintainer_email="lctk@ntu.edu.tw",
    description="LCTK projects: the lctk command",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["lctk = lctk_project.cli:main"]},
)
