"""Tests for hand_features with synthetic hands (no camera needed).
Run: python -m pytest -q"""
import math
import random

from hand_features import (HandCommandBuilder, OneEuroFilter, classify,
                           pinch_ratio)


def make_hand(ext=(True, True, True, True), pinch=False, scale=0.2,
              cx=0.5, cy=0.6):
    """Upright synthetic right hand, wrist at bottom. Each finger is
    [mcp, pip, dip, tip]; curled fingers fold back toward the palm."""
    s = scale
    lm = [None] * 21
    lm[0] = (cx, cy + 0.5 * s)
    mcp_x = [-0.30, -0.10, 0.10, 0.28]          # index..pinky
    for f, (x_off, e) in enumerate(zip(mcp_x, ext)):
        base = 5 + 4 * f
        mx, my = cx + x_off * s, cy - 0.5 * s
        lm[base] = (mx, my)
        if e:
            pts = [(mx, my - 0.35 * s), (mx, my - 0.6 * s), (mx, my - 0.8 * s)]
        else:
            pts = [(mx, my - 0.2 * s), (mx, my), (mx, my + 0.15 * s)]
        lm[base + 1], lm[base + 2], lm[base + 3] = pts
    # thumb
    lm[1] = (cx - 0.35 * s, cy + 0.3 * s)
    lm[2] = (cx - 0.5 * s, cy + 0.1 * s)
    lm[3] = (cx - 0.55 * s, cy - 0.1 * s)
    if pinch:
        ix, iy = lm[8]
        lm[4] = (ix + 0.02 * s, iy + 0.02 * s)
    elif not any(ext):
        lm[4] = (cx - 0.2 * s, cy - 0.3 * s)    # thumb over curled index
    else:
        lm[4] = (cx - 0.7 * s, cy - 0.2 * s)
    return lm


def test_gestures():
    assert classify(make_hand()) == "open"
    assert classify(make_hand(ext=(False,) * 4)) == "fist"
    assert classify(make_hand(ext=(True, False, False, False))) == "point"
    assert classify(make_hand(pinch=True)) == "pinch"


def test_pinch_ratio_scale_invariant():
    a = pinch_ratio(make_hand(scale=0.1))
    b = pinch_ratio(make_hand(scale=0.3))
    assert math.isclose(a, b, rel_tol=1e-6)


def test_grip_hysteresis_and_deadman():
    b = HandCommandBuilder()
    t = 0.0
    assert not b.update(make_hand(), t).grip
    t += 0.03
    assert b.update(make_hand(pinch=True), t).grip
    t += 0.03
    c = b.update(make_hand(ext=(False,) * 4), t)   # fist
    assert c.enabled is False and c.grip is True     # grip frozen
    t += 0.03
    assert not b.update(make_hand(), t).grip
    assert b.update(None, t + 0.03).enabled is False


def test_one_euro_reduces_jitter():
    random.seed(0)
    f = OneEuroFilter(min_cutoff=1.2, beta=0.08)
    raw, out = [], []
    for i in range(300):
        x = 0.5 + random.gauss(0, 0.01)
        raw.append(x)
        out.append(f(x, i / 30))
    var = lambda v: sum((a - 0.5) ** 2 for a in v[50:]) / len(v[50:])  # noqa
    assert var(out) < 0.3 * var(raw)


def test_wrist_roll_upright_is_zero():
    from hand_features import wrist_roll
    lm = make_hand()
    lm[9] = (lm[0][0], lm[0][1] - 0.1)          # middle MCP straight above
    assert abs(wrist_roll(lm)) < 1e-6
    # tilt: move the middle MCP to the right of the wrist
    lm = make_hand()
    lm[9] = (lm[0][0] + 0.1, lm[0][1] - 0.1)
    assert math.isclose(wrist_roll(lm), math.pi / 4, rel_tol=1e-6)
