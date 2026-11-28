import os
from glob import glob

from setuptools import setup

package_name = "fr3_teleop_support"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="equipo",
    maintainer_email="equipo@example.com",
    description="Nodos de apoyo para teleoperar un FR3 con el controlador CRISP",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "teleop_gate = fr3_teleop_support.teleop_gate:main",
            "wrench_feedback = fr3_teleop_support.wrench_feedback:main",
            "gripper_button = fr3_teleop_support.gripper_button:main",
        ],
    },
)
