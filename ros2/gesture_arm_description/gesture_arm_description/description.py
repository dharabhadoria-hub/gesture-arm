"""
description.py - builds the robot_description string from the xacro.

Why strip comments: gazebo_ros2_control (Humble) passes the whole URDF to
its controller manager as a `--param robot_description:=...` override, and
ROS parses that value as YAML. Comment text such as "(prismatic, m): 0 = open"
contains ": " which YAML reads as a mapping, the parse fails, and the
controller manager never starts. Removing all XML comments makes the
description safe no matter what the comments say.
"""
import os
import xml.dom.minidom

import xacro
from ament_index_python.packages import get_package_share_directory


def _remove_comments(node):
    for child in list(node.childNodes):
        if child.nodeType == xml.dom.minidom.Node.COMMENT_NODE:
            node.removeChild(child)
        else:
            _remove_comments(child)


def build_robot_description(xacro_path=None):
    if xacro_path is None:
        xacro_path = os.path.join(
            get_package_share_directory("gesture_arm_description"),
            "urdf", "arm.urdf.xacro")
    doc = xacro.process_file(xacro_path)
    _remove_comments(doc)
    return doc.toxml()
