"""
ik.py - analytic forward and inverse kinematics for the GestureArm.
No ROS imports, so it is unit-tested directly.

Geometry (metres, from arm.urdf.xacro). At all-zero joints the arm points
straight up. Pitch joints rotate about y, so a positive angle tilts the
arm toward +x (forward).

  base_yaw axis at the origin; shoulder joint at height H0 = 0.05 + 0.10
  L1 = upper arm 0.25   L2 = forearm 0.22
  L3 = wrist_pitch joint -> tcp = wrist 0.06 + palm 0.02 + 0.045 (3/4 finger)

In the arm's vertical plane, with angles measured from vertical:
  phi1 = shoulder, phi2 = shoulder + elbow, phi3 = phi2 + wrist_pitch
  r = L1 sin(phi1) + L2 sin(phi2) + L3 sin(phi3)    (horizontal reach)
  h = L1 cos(phi1) + L2 cos(phi2) + L3 cos(phi3)    (height above shoulder)
phi3 is the tool angle: 0 = gripper pointing up, pi = pointing straight down.
"""
import math
from dataclasses import dataclass

H0 = 0.15
L1 = 0.25
L2 = 0.22
L3 = 0.06 + 0.02 + 0.045   # wrist link + palm + tcp offset (finger_l * 0.75)

JOINT_NAMES = ["base_yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll"]
LIMITS = {  # must match arm.urdf.xacro
    "base_yaw": (-math.pi, math.pi),
    "shoulder": (-1.7, 1.7),
    "elbow": (-2.5, 2.5),
    "wrist_pitch": (-2.0, 2.0),
    "wrist_roll": (-math.pi, math.pi),
}


def fk(q):
    """Joint angles [yaw, shoulder, elbow, wrist_pitch, roll] -> tcp (x, y, z)."""
    yaw, s, e, w, _ = q
    p1, p2, p3 = s, s + e, s + e + w
    r = L1 * math.sin(p1) + L2 * math.sin(p2) + L3 * math.sin(p3)
    h = L1 * math.cos(p1) + L2 * math.cos(p2) + L3 * math.cos(p3)
    return (r * math.cos(yaw), r * math.sin(yaw), H0 + h)


@dataclass
class IKResult:
    q: list            # 5 joint angles
    reached: bool      # False if the target had to be pulled back into reach
    error: float       # distance between requested and achieved tcp (m)
    tool_angle: float  # tool angle actually used (pi = straight down)


def _within_limits(q):
    return all(LIMITS[n][0] - 1e-9 <= v <= LIMITS[n][1] + 1e-9
               for n, v in zip(JOINT_NAMES, q))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik(x, y, z, roll=0.0, tool_angle=math.pi, max_tilt=0.9, tilt_step=0.05):
    """tcp target (base frame, m) -> joint angles.

    Tries the requested tool_angle first (default pi = gripper straight
    down, what picking needs). High or far targets can't be reached that
    way because the wrist hits its limit, so the gripper is then tilted
    toward horizontal in small steps, at most max_tilt rad, only as much
    as needed. Out-of-reach targets are pulled back to the nearest
    reachable point (reached=False). None = nothing respects the limits."""
    n = int(round(max_tilt / tilt_step))
    for i in range(n + 1):
        res = _ik_fixed_tool(x, y, z, roll, tool_angle - i * tilt_step)
        if res is not None and res.reached:
            return res
    # nothing exact: best effort with the gripper straight down
    for i in range(n + 1):
        res = _ik_fixed_tool(x, y, z, roll, tool_angle - i * tilt_step)
        if res is not None:
            return res
    return None


def _ik_fixed_tool(x, y, z, roll, tool_angle, prefer_elbow_up=True):
    yaw = math.atan2(y, x) if (abs(x) > 1e-9 or abs(y) > 1e-9) else 0.0
    r = math.hypot(x, y)
    h = z - H0

    # wrist point = tcp moved back along the tool by L3
    rw = r - L3 * math.sin(tool_angle)
    hw = h - L3 * math.cos(tool_angle)

    # keep the wrist point inside the annulus the 2-link arm can reach
    d = math.hypot(rw, hw)
    d_max = (L1 + L2) * 0.999
    d_min = abs(L1 - L2) * 1.001 + 1e-3
    reached = True
    if d > d_max or d < d_min:
        reached = False
        scale = (d_max if d > d_max else d_min) / max(d, 1e-9)
        rw, hw = rw * scale, hw * scale
        if d < 1e-9:
            rw, hw = d_min, 0.0

    c = (rw * rw + hw * hw - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    c = max(-1.0, min(1.0, c))
    candidates = []
    for sign in ((1, -1) if prefer_elbow_up else (-1, 1)):
        e = sign * math.acos(c)
        s = math.atan2(rw, hw) - math.atan2(L2 * math.sin(e), L1 + L2 * math.cos(e))
        w = tool_angle - s - e
        q = [yaw, _wrap(s), e, _wrap(w), _wrap(roll)]
        if _within_limits(q):
            candidates.append(q)
    if not candidates:
        return None
    q = candidates[0]
    ax, ay, az = fk(q)
    err = math.dist((ax, ay, az), (x, y, z))
    return IKResult(q=q, reached=reached and err < 1e-6, error=err,
                    tool_angle=tool_angle)
