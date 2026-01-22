import os
from glob import glob
from setuptools import find_packages, setup

package_name = "chery_paint_ros2"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(
        include=[package_name, package_name + ".*"], exclude=["test"]
    ),
    data_files=[
        ("share/" + package_name, ["package.xml"]),
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="xuhongwei",
    maintainer_email="xuhongwei@example.com",
    description="AUBO i10 喷漆系统 - 基于行为树的MoveIt2控制",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "paint_node = chery_paint_ros2.scripts.paint_node:main",
            "pytrees_node = chery_paint_ros2.scripts.pytrees_node:main",
        ],
    },
)
