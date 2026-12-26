from setuptools import setup

package_name = "lctk_constellation"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_data={package_name: ["web/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="NEWSLAB NTU",
    maintainer_email="lctk@ntu.edu.tw",
    description="Constellation: joint multi-sensor calibration graph",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "constellation_solver = lctk_constellation.node:main",
            "constellation = lctk_constellation.cli:main",
        ],
    },
)
