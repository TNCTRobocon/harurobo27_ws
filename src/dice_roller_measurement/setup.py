from setuptools import find_packages, setup
import os
from glob import glob

package_name = "dice_roller_measurement"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="miquiteru",
    maintainer_email="miquiteru@example.com",
    description="Independent timing and CAN event recorder for dice_roller actions.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "dice_roller_measurement_node = dice_roller_measurement.node:main",
        ],
    },
)
