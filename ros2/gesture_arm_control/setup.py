from glob import glob

from setuptools import setup

package_name = "gesture_arm_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Dhara Bhadoria",
    description="Hand-to-arm teleoperation: mapping, IK, safety",
    license="MIT",
    entry_points={
        "console_scripts": [
            "hand_to_arm = gesture_arm_control.hand_to_arm:main",
        ],
    },
)
