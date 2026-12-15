"""Tripod gait and leg inverse kinematics for the printed mwilmar hexapod.

This file has no ROS in it. It is the reference for the gait that will run on the
robot's microcontroller, so keep it plain enough to port line by line to C/C++:
only `math`, fixed-size lists, one state dict, no numpy.

Units: metres, radians, seconds.
Body frame = base_link: origin at the body centre, x forward, y left, z up,
z = 0 at the bottom surface of the body.
Joint angles follow hexapod_model.xacro:
  coxa  + = counter-clockwise seen from above, 0 = leg along its mounting angle
  femur + = femur tip down, 0 = horizontal
  tibia + = knee bends down, 0 = tibia in line with the femur
A real servo turns these angles into pulse widths through its own calibration
table (centre offset, direction, us per degree); that table is not part of this file.
"""
import math

# Leg order = joint order of the controller (phantomx_control.yaml).
LEG_NAMES = ('RF', 'LF', 'RM', 'LM', 'RR', 'LR')

# Coxa axis position (x, y, z) in the body frame and mounting angle, per leg.
# Measured on the printed robot; same values as hexapod_model.xacro.
LEG_MOUNTS = (
    (0.07137, -0.04680, 0.01299, -math.pi / 4),
    (0.07137, 0.04680, 0.01299, math.pi / 4),
    (0.0, -0.05497, 0.01289, -math.pi / 2),
    (0.0, 0.05497, 0.01289, math.pi / 2),
    (-0.07137, -0.04680, 0.01299, -3 * math.pi / 4),
    (-0.07137, 0.04680, 0.01299, 3 * math.pi / 4),
)

COXA_LEN = 0.03049   # coxa axis -> femur axis, horizontal
FEMUR_LEN = 0.04539  # femur axis -> tibia axis
TIBIA_LEN = 0.0731   # tibia axis -> foot tip

# Joint limits. Model values until the measured min-max table of the robot exists.
COXA_MIN, COXA_MAX = -math.pi / 2, math.pi / 2
FEMUR_MIN, FEMUR_MAX = -math.pi / 2, math.pi / 2
TIBIA_MIN, TIBIA_MAX = 0.0, math.pi

# Tripod A = RF, LM, RR swings in the first half of the cycle, tripod B = LF, RM, LR in the second.
PHASE_OFFSET = (0.0, 0.5, 0.5, 0.0, 0.0, 0.5)

# Gait parameters, named as in the roadmap (ranges to tune on the robot in brackets).
DEFAULT_PARAMS = {
    'step_length': 0.03,   # longest stride of a foot, m [0.020-0.040]
    'step_height': 0.02,   # foot lift at mid-swing, m [0.015-0.025]
    'period': 0.8,         # one full gait cycle, s [0.6-1.2]
    'body_height': 0.045,  # body bottom above the ground, m
    'foot_reach': 0.065,   # standing foot, horizontal distance from the coxa axis, m
}


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def leg_fk(leg, coxa, femur, tibia):
    """Foot tip (x, y, z) in the body frame for one leg's joint angles."""
    mx, my, mz, yaw = LEG_MOUNTS[leg]
    r = COXA_LEN + FEMUR_LEN * math.cos(femur) + TIBIA_LEN * math.cos(femur + tibia)
    h = -FEMUR_LEN * math.sin(femur) - TIBIA_LEN * math.sin(femur + tibia)
    a = yaw + coxa
    return (mx + r * math.cos(a), my + r * math.sin(a), mz + h)


def leg_ik(leg, x, y, z):
    """Joint angles (coxa, femur, tibia, ok) that put the foot tip at (x, y, z).

    Never returns NaN: an unreachable point is clamped to the nearest reachable
    pose and every angle to its joint limit; ok is False when anything was clamped.
    """
    mx, my, mz, yaw = LEG_MOUNTS[leg]
    dx, dy, h = x - mx, y - my, z - mz
    coxa = _wrap(math.atan2(dy, dx) - yaw)
    r = math.hypot(dx, dy) - COXA_LEN
    c = (r * r + h * h - FEMUR_LEN ** 2 - TIBIA_LEN ** 2) / (2 * FEMUR_LEN * TIBIA_LEN)
    ok = -1.0 <= c <= 1.0
    tibia = math.acos(_clamp(c, -1.0, 1.0))
    femur = _wrap(math.atan2(-h, r) - math.atan2(TIBIA_LEN * math.sin(tibia),
                                                 FEMUR_LEN + TIBIA_LEN * math.cos(tibia)))
    lim = ((coxa, COXA_MIN, COXA_MAX), (femur, FEMUR_MIN, FEMUR_MAX), (tibia, TIBIA_MIN, TIBIA_MAX))
    out = []
    for v, lo, hi in lim:
        cv = _clamp(v, lo, hi)
        ok = ok and cv == v
        out.append(cv)
    return out[0], out[1], out[2], ok


def neutral_foot(leg, params):
    """Standing foot position of a leg in the body frame."""
    mx, my, _, yaw = LEG_MOUNTS[leg]
    reach = params['foot_reach']
    return (mx + reach * math.cos(yaw), my + reach * math.sin(yaw), -params['body_height'])


def max_speeds(params):
    """Fastest (linear m/s, angular rad/s) the gait can walk with these parameters."""
    half = params['period'] / 2
    radius = max(math.hypot(*neutral_foot(i, params)[:2]) for i in range(6))
    return params['step_length'] / half, params['step_length'] / radius / half


def limit_command(vx, vy, wz, params):
    """Scale a velocity command down so that no foot needs a stride longer than step_length."""
    v_max, w_max = max_speeds(params)
    load = math.hypot(vx, vy) / v_max + abs(wz) / w_max
    if load > 1.0:
        return vx / load, vy / load, wz / load
    return vx, vy, wz


def new_gait_state(params):
    """Robot standing still with every foot at its neutral point."""
    feet = [list(neutral_foot(i, params)) for i in range(6)]
    return {
        'walking': False,
        'phase': 0.0,
        'feet': feet,
        'liftoff': [f[:] for f in feet],
        'in_swing': [False] * 6,
    }


def gait_step(state, vx, vy, wz, dt, params):
    """Advance the gait by dt for body velocity (vx, vy, wz); return 18 joint angles.

    Feet on the ground move opposite to the body, so they stay put on the floor.
    Feet in the air travel on a raised arc to where they must land to start the
    next stance centred on their neutral point. With a zero command the robot
    keeps stepping until every foot is back at neutral, then stands still.
    """
    vx, vy, wz = limit_command(vx, vy, wz, params)
    moving = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
    period = params['period']
    ground = -params['body_height']
    feet = state['feet']

    if not state['walking'] and moving:
        state['walking'] = True
        state['phase'] = 0.0
        state['in_swing'] = [False] * 6

    if state['walking']:
        state['phase'] = (state['phase'] + dt / period) % 1.0
        landed = False
        for i in range(6):
            lp = (state['phase'] + PHASE_OFFSET[i]) % 1.0
            p = feet[i]
            if lp < 0.5:  # swing
                if not state['in_swing'][i]:
                    # The foot leaves the floor during this tick: until then it stays put.
                    x, y = p[0], p[1]
                    p[0] = x - (vx - wz * y) * dt
                    p[1] = y - (vy + wz * x) * dt
                    state['in_swing'][i] = True
                    state['liftoff'][i] = p[:]
                u = lp / 0.5
                n = neutral_foot(i, params)
                # Land where the next stance, centred on neutral, begins.
                tx = n[0] + (vx - wz * n[1]) * period / 4
                ty = n[1] + (vy + wz * n[0]) * period / 4
                s = (1 - math.cos(math.pi * u)) / 2
                lo = state['liftoff'][i]
                p[0] = lo[0] + (tx - lo[0]) * s
                p[1] = lo[1] + (ty - lo[1]) * s
                p[2] = ground + params['step_height'] * math.sin(math.pi * u)
            else:  # stance: the foot is fixed on the floor, the body moves over it
                if state['in_swing'][i]:
                    state['in_swing'][i] = False
                    landed = True
                x, y = p[0], p[1]
                p[0] = x - (vx - wz * y) * dt
                p[1] = y - (vy + wz * x) * dt
                p[2] = ground
        if landed and not moving:
            settled = all(
                math.hypot(feet[i][0] - neutral_foot(i, params)[0],
                           feet[i][1] - neutral_foot(i, params)[1]) < 0.001
                for i in range(6))
            if settled:
                state['walking'] = False
                for i in range(6):
                    feet[i][:] = list(neutral_foot(i, params))
                    state['in_swing'][i] = False

    angles = []
    for i in range(6):
        c, f, t, _ = leg_ik(i, feet[i][0], feet[i][1], feet[i][2])
        angles += [c, f, t]
    return angles
