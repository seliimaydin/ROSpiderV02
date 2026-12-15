import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import gait_core as g  # noqa: E402

P = g.DEFAULT_PARAMS


def test_ik_round_trip_1000_random_points():
    # Roadmap criterion: |FK(IK(p)) - p| < 0.5 mm on 1000 random reachable points.
    rnd = random.Random(1)
    n = 0
    while n < 1000:
        leg = rnd.randrange(6)
        c = rnd.uniform(g.COXA_MIN, g.COXA_MAX)
        f = rnd.uniform(g.FEMUR_MIN, g.FEMUR_MAX)
        t = rnd.uniform(0.05, g.TIBIA_MAX - 0.05)
        reach = g.COXA_LEN + g.FEMUR_LEN * math.cos(f) + g.TIBIA_LEN * math.cos(f + t)
        if reach < 0.01:  # foot behind the coxa axis: not a pose the gait uses
            continue
        p = g.leg_fk(leg, c, f, t)
        c2, f2, t2, ok = g.leg_ik(leg, *p)
        assert ok
        q = g.leg_fk(leg, c2, f2, t2)
        assert math.dist(p, q) < 0.0005
        n += 1


def test_standing_pose_matches_the_model():
    # Femur 19 deg up, knee ~65 deg: the stance start_golem.sh sends.
    for leg in range(6):
        c, f, t, ok = g.leg_ik(leg, *g.neutral_foot(leg, P))
        assert ok
        assert abs(c) < 1e-9
        assert abs(f - -0.33) < 0.01
        assert abs(t - 2.018) < 0.01


def test_unreachable_point_is_clamped_not_nan():
    c, f, t, ok = g.leg_ik(0, 1.0, 1.0, -1.0)
    assert not ok
    assert all(math.isfinite(v) for v in (c, f, t))


def _walk(vx, vy, wz, seconds, dt=0.02):
    """Walk in a world frame; return the largest slide of a foot while it is on the ground."""
    state = g.new_gait_state(P)
    bx = by = byaw = 0.0
    planted = {}
    worst = 0.0
    for _ in range(int(seconds / dt)):
        angles = g.gait_step(state, vx, vy, wz, dt, P)
        assert all(math.isfinite(a) for a in angles)
        cvx, cvy, cwz = g.limit_command(vx, vy, wz, P)
        bx += (cvx * math.cos(byaw) - cvy * math.sin(byaw)) * dt
        by += (cvx * math.sin(byaw) + cvy * math.cos(byaw)) * dt
        byaw += cwz * dt
        on_ground = 0
        for i in range(6):
            fx, fy, fz = g.leg_fk(i, *angles[3 * i:3 * i + 3])
            wx = bx + fx * math.cos(byaw) - fy * math.sin(byaw)
            wy = by + fx * math.sin(byaw) + fy * math.cos(byaw)
            if abs(fz + P['body_height']) < 1e-6:
                on_ground += 1
                if i in planted:
                    worst = max(worst, math.dist(planted[i], (wx, wy)))
                else:
                    planted[i] = (wx, wy)
            else:
                planted.pop(i, None)
        assert on_ground >= 3  # tripod: never fewer than three feet down
    return worst, state


def test_feet_on_the_ground_do_not_slide():
    for cmd in ((0.05, 0.0, 0.0), (0.0, 0.0, 0.3), (0.03, 0.01, 0.2), (-0.04, 0.0, -0.1)):
        worst, _ = _walk(*cmd, seconds=4.0)
        assert worst < 0.001, cmd


def test_command_is_limited_to_the_stride():
    v_max, w_max = g.max_speeds(P)
    vx, vy, wz = g.limit_command(0.35, 0.0, 1.5, P)
    assert math.hypot(vx, vy) / v_max + abs(wz) / w_max <= 1.0 + 1e-9


def test_robot_settles_to_standing_after_stop():
    state = g.new_gait_state(P)
    for _ in range(100):
        g.gait_step(state, 0.05, 0.0, 0.1, 0.02, P)
    for _ in range(int(2 * P['period'] / 0.02)):
        g.gait_step(state, 0.0, 0.0, 0.0, 0.02, P)
    assert not state['walking']
    for i in range(6):
        assert math.dist(state['feet'][i], g.neutral_foot(i, P)) < 1e-9
