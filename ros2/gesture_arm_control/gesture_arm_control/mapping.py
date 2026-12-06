"""
mapping.py - hand command (camera image) -> tcp target (robot base frame),
plus the rate limiters that keep the motion safe. No ROS imports.

Assumed setup: you stand BEHIND the robot, both facing the same way, and
the webcam faces you. The tracker mirrors the image, so:
  hand right  (image x up)       -> robot right  (-y)
  hand up     (image y down)     -> tcp up       (+z)
  hand closer (palm size bigger) -> reach further (+x)
"""
import math
from dataclasses import dataclass


@dataclass
class Workspace:
    # tcp box in the robot base frame (m). Kept inside what the arm can
    # reach with the gripper pointing down.
    x_min: float = 0.18
    x_max: float = 0.38
    y_min: float = -0.22
    y_max: float = 0.22
    z_min: float = 0.03
    z_max: float = 0.35

    def clamp(self, x, y, z):
        return (min(max(x, self.x_min), self.x_max),
                min(max(y, self.y_min), self.y_max),
                min(max(z, self.z_min), self.z_max))


@dataclass
class HandCalibration:
    # image region your hand actually uses (0..1); edges of the image are
    # avoided because tracking gets unreliable there
    img_x_min: float = 0.15
    img_x_max: float = 0.85
    img_y_min: float = 0.15
    img_y_max: float = 0.85
    # palm size (tracker "depth") when the hand is far from / near the camera
    depth_far: float = 0.10
    depth_near: float = 0.22


def _norm(v, lo, hi):
    return min(max((v - lo) / max(hi - lo, 1e-9), 0.0), 1.0)


def hand_to_target(hx, hy, depth, cal: HandCalibration, ws: Workspace):
    """Normalised hand command -> clamped tcp target (x, y, z)."""
    u = _norm(hx, cal.img_x_min, cal.img_x_max)        # 0 left .. 1 right
    v = _norm(hy, cal.img_y_min, cal.img_y_max)        # 0 top  .. 1 bottom
    k = _norm(depth, cal.depth_far, cal.depth_near)    # 0 far  .. 1 near
    x = ws.x_min + k * (ws.x_max - ws.x_min)
    y = ws.y_max - u * (ws.y_max - ws.y_min)           # right -> -y
    z = ws.z_max - v * (ws.z_max - ws.z_min)           # up -> +z
    return ws.clamp(x, y, z)


def limit_step(current, target, max_step):
    """Move a point toward target by at most max_step (m)."""
    d = math.dist(current, target)
    if d <= max_step or d < 1e-12:
        return tuple(target)
    f = max_step / d
    return tuple(c + f * (t - c) for c, t in zip(current, target))


def limit_joint_step(current, target, max_step):
    """Per-joint rate limit: no joint moves more than max_step (rad)."""
    return [c + max(-max_step, min(max_step, t - c))
            for c, t in zip(current, target)]
