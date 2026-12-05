"""Checks that the xacro builds and that every joint the controllers use
exists in the URDF with ros2_control interfaces. Run via colcon test."""
import os
import subprocess
import xml.etree.ElementTree as ET

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)


def build_urdf():
    out = subprocess.run(["xacro", os.path.join(PKG, "urdf", "arm.urdf.xacro")],
                         check=True, capture_output=True, text=True)
    return ET.fromstring(out.stdout)


def controller_joints():
    with open(os.path.join(PKG, "config", "controllers.yaml")) as f:
        cfg = yaml.safe_load(f)
    return (cfg["arm_controller"]["ros__parameters"]["joints"]
            + cfg["gripper_controller"]["ros__parameters"]["joints"])


def test_controller_joints_exist_and_are_controlled():
    root = build_urdf()
    urdf_joints = {j.get("name") for j in root.findall("joint")}
    rc_joints = {j.get("name") for j in root.find("ros2_control").findall("joint")}
    for name in controller_joints():
        assert name in urdf_joints, f"{name} missing from URDF"
        assert name in rc_joints, f"{name} missing from <ros2_control>"


def test_every_moving_link_has_inertia():
    root = build_urdf()
    children = {j.find("child").get("link")
                for j in root.findall("joint") if j.get("type") != "fixed"}
    for link in root.findall("link"):
        if link.get("name") in children:
            assert link.find("inertial") is not None, link.get("name")


def test_description_survives_ros_yaml_parsing():
    """gazebo_ros2_control passes robot_description as a YAML parameter
    override. The text must parse as one YAML string, and nothing may be
    lost (e.g. a ' #' would silently cut the rest off as a YAML comment)."""
    import sys
    sys.path.insert(0, PKG)
    from gesture_arm_description.description import build_robot_description
    desc = build_robot_description(os.path.join(PKG, "urdf", "arm.urdf.xacro"))
    assert "<!--" not in desc
    parsed = yaml.safe_load(desc)
    assert isinstance(parsed, str)
    assert parsed.split() == desc.split()
