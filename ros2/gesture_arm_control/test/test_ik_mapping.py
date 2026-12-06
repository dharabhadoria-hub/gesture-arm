import math
import random

from gesture_arm_control.ik import LIMITS, JOINT_NAMES, fk, ik
from gesture_arm_control.mapping import (HandCalibration, Workspace,
                                         hand_to_target, limit_joint_step,
                                         limit_step)


def test_fk_zero_pose_points_up():
    x, y, z = fk([0, 0, 0, 0, 0])
    assert abs(x) < 1e-9 and abs(y) < 1e-9
    assert math.isclose(z, 0.15 + 0.25 + 0.22 + 0.125)


def test_ik_round_trip_over_whole_workspace():
    ws = Workspace()
    n = 0
    for ix in range(11):
        for iy in range(11):
            for iz in range(11):
                x = ws.x_min + ix / 10 * (ws.x_max - ws.x_min)
                y = ws.y_min + iy / 10 * (ws.y_max - ws.y_min)
                z = ws.z_min + iz / 10 * (ws.z_max - ws.z_min)
                res = ik(x, y, z)
                assert res is not None, (x, y, z)
                assert res.reached, (x, y, z, res.error)
                assert res.error < 1e-6
                for name, v in zip(JOINT_NAMES, res.q):
                    lo, hi = LIMITS[name]
                    assert lo <= v <= hi
                # gripper points down, tilted at most 0.9 rad when needed
                _, s, e, w, _ = res.q
                assert math.isclose(s + e + w, res.tool_angle, abs_tol=1e-6)
                assert math.pi - 0.9 - 1e-9 <= res.tool_angle <= math.pi
                n += 1
    assert n == 1331


def test_low_targets_keep_gripper_straight_down():
    """Picking height (cube on the floor/table) must not tilt the gripper."""
    ws = Workspace()
    for x in (ws.x_min, (ws.x_min + ws.x_max) / 2, ws.x_max):
        for y in (ws.y_min, 0.0, ws.y_max):
            res = ik(x, y, 0.05)
            assert res.reached and math.isclose(res.tool_angle, math.pi)


def test_ik_unreachable_target_is_pulled_back():
    res = ik(2.0, 0.0, 0.2)
    assert res is not None and not res.reached
    x, y, z = fk(res.q)
    assert x < 2.0 and abs(y) < 1e-9


def test_mapping_directions_and_clamp():
    cal, ws = HandCalibration(), Workspace()
    left = hand_to_target(0.2, 0.5, 0.16, cal, ws)
    right = hand_to_target(0.8, 0.5, 0.16, cal, ws)
    assert right[1] < left[1]                         # hand right -> -y
    high = hand_to_target(0.5, 0.2, 0.16, cal, ws)
    low = hand_to_target(0.5, 0.8, 0.16, cal, ws)
    assert high[2] > low[2]                           # hand up -> up
    far = hand_to_target(0.5, 0.5, 0.10, cal, ws)
    near = hand_to_target(0.5, 0.5, 0.22, cal, ws)
    assert near[0] > far[0]                           # closer -> reach
    x, y, z = hand_to_target(-5, 9, 99, cal, ws)
    assert (ws.x_min <= x <= ws.x_max and ws.y_min <= y <= ws.y_max
            and ws.z_min <= z <= ws.z_max)


def test_rate_limiters():
    p = limit_step((0, 0, 0), (1, 0, 0), 0.1)
    assert math.isclose(p[0], 0.1)
    assert limit_step((0, 0, 0), (0.05, 0, 0), 0.1) == (0.05, 0, 0)
    q = limit_joint_step([0, 0], [1, -0.01], 0.05)
    assert q == [0.05, -0.01]


def test_random_targets_never_violate_limits():
    random.seed(1)
    for _ in range(2000):
        res = ik(random.uniform(-1, 1), random.uniform(-1, 1),
                 random.uniform(-0.5, 1.2))
        if res is not None:
            for name, v in zip(JOINT_NAMES, res.q):
                lo, hi = LIMITS[name]
                assert lo <= v <= hi
