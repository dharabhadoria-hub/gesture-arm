from setuptools import setup

package_name = "gesture_arm_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Prithvi Singh Bhadoria",
    description="UDP hand commands -> ROS 2 topics",
    license="MIT",
    entry_points={
        "console_scripts": [
            "udp_bridge = gesture_arm_bridge.udp_bridge:main",
        ],
    },
)
