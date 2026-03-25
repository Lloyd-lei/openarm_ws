import os
from glob import glob
from setuptools import setup, find_packages

package_name = "openarmx_shadow"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    include_package_data=True,
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="OpenArmX Dev",
    maintainer_email="dev@openarmx.com",
    description="Shadow mode teleoperation for OpenArmX",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "teleop_node = openarmx_shadow.teleop_node:main",
            "motion_player_node = openarmx_shadow.motion_player_node:main",
        ],
    },
)
