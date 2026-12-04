"""packet.py - parse and validate one UDP hand-command packet.
No ROS imports, so it can be unit-tested anywhere."""
import json
import math

REQUIRED = {"t": float, "x": float, "y": float, "depth": float,
            "roll": float, "grip": bool, "enabled": bool, "gesture": str}


def parse_packet(data: bytes):
    """Returns a dict, or None if the packet is malformed. Never raises:
    one bad packet must not crash the robot side."""
    try:
        d = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return None
    if not isinstance(d, dict):
        return None
    out = {}
    for key, typ in REQUIRED.items():
        if key not in d:
            return None
        v = d[key]
        if typ is float:
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                return None
            v = float(v)
            if not math.isfinite(v):
                return None
        elif not isinstance(v, typ):
            return None
        out[key] = v
    # clamp image coordinates to [0, 1]
    out["x"] = min(max(out["x"], 0.0), 1.0)
    out["y"] = min(max(out["y"], 0.0), 1.0)
    return out


def yaw_to_quaternion(yaw):
    """Rotation about z -> (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
