"""Example lctk projects, installed under share/lctk_examples/examples/<name>/."""

import os

from setuptools import setup

package_name = "lctk_examples"


def example_files():
    files = []
    for directory, _, names in os.walk("examples"):
        if names:
            target = os.path.join("share", package_name, directory)
            files.append((target, [os.path.join(directory, n) for n in names]))
    return files


setup(
    name=package_name,
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        *example_files(),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="NEWSLAB NTU",
    maintainer_email="lctk@ntu.edu.tw",
    description="Example lctk projects",
    license="MIT",
)
