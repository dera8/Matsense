"""Shared pieces of the closed-loop AEB study (config/closed_loop_aeb_plan.md, with its amendments).

Everything here is fixed by the plan: the AEB rule, the ego and lead kinematics, the path geometry and
the collision test. No CARLA import, so the offline evaluation and the closed-loop check use the same code.
"""
from __future__ import annotations

import math

import numpy as np

DT = 0.1                 # s, one LiDAR turn per tick (10 Hz)
A_BRAKE = 6.0            # m/s^2
T_LAT = 0.2              # s, detection + actuation
MARGIN = 3.0             # m
CORRIDOR = 1.6           # m, |y| of the detection centre
LEAD_T_BRAKE = 2.0       # s, S3: the lead brakes 2 s after the start
LEAD_GAP0 = 40.0         # m, S3: lead centre ahead of the ego centre at t = 0 (amendment 2)
STATIC_S = 70.0          # m, S1/S2: target centre ahead of the ego start
S2_LATERAL = 0.8         # m, S2: towards the kerb (right in CARLA's frame)
S0_LENGTH = 80.0         # m
PATH_LENGTH = 110.0      # m of lane stored per site
PATH_STEP = 0.5          # m


# ---------------------------------------------------------------- path
def path_pose(path: dict, s: float, lateral: float = 0.0) -> tuple[float, float, float, float, float]:
    """(x, y, z, yaw_deg, pitch_deg) at arc length s, shifted `lateral` metres to the right."""
    S = np.asarray(path["s"])
    if s < 0 or s > S[-1]:
        raise ValueError(f"s = {s:.2f} m outside the stored path (0..{S[-1]:.1f})")
    yaw = np.unwrap(np.radians(path["yaw"]))
    x = float(np.interp(s, S, path["x"])); y = float(np.interp(s, S, path["y"]))
    z = float(np.interp(s, S, path["z"])); p = float(np.interp(s, S, path["pitch"]))
    psi = float(np.interp(s, S, yaw))
    # CARLA: x forward, y right (left-handed); right vector of yaw psi is (-sin psi, cos psi)
    x += lateral * -math.sin(psi); y += lateral * math.cos(psi)
    return x, y, z, math.degrees(psi), p


# ---------------------------------------------------------------- kinematics
def threshold(v: float) -> float:
    return v * v / (2 * A_BRAKE) + v * T_LAT + MARGIN


def ego_state(t: float, v: float, t_brake: float | None) -> tuple[float, float]:
    """(s, speed) of the ego at time t; braking from t_brake (None: never)."""
    if t_brake is None or t <= t_brake:
        return v * t, v
    tau = min(t - t_brake, v / A_BRAKE)
    return v * t_brake + v * tau - 0.5 * A_BRAKE * tau * tau, v - A_BRAKE * tau


def lead_state(t: float, v: float) -> tuple[float, float]:
    """S3 lead: (s, speed); starts LEAD_GAP0 ahead at speed v, brakes at LEAD_T_BRAKE to a stop."""
    return ego_state(t, v, LEAD_T_BRAKE)[0] + LEAD_GAP0, ego_state(t, v, LEAD_T_BRAKE)[1]


def target_state(inst: dict, t: float) -> tuple[float, float] | None:
    sc = inst["scenario"]
    if sc == "S0":
        return None
    if sc == "S3":
        return lead_state(t, inst["v"])
    return STATIC_S, 0.0


def target_lateral(inst: dict) -> float:
    return S2_LATERAL if inst["scenario"] == "S2" else 0.0


# ---------------------------------------------------------------- geometry
def _corners(cx, cy, yaw_deg, ex, ey):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[cx + c * dx - s * dy, cy + s * dx + c * dy]
                     for dx, dy in ((ex, ey), (ex, -ey), (-ex, -ey), (-ex, ey))])


def boxes_overlap(b1, b2) -> bool:
    """2-D separating-axis test; b = (cx, cy, yaw_deg, ext_x, ext_y)."""
    P, Q = _corners(*b1), _corners(*b2)
    for poly in (P, Q):
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            n = np.array([-e[1], e[0]])
            a, b = P @ n, Q @ n
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def world_box(path: dict, s: float, lateral: float, bb_loc: list, bb_ext: list):
    x, y, _, yaw, _ = path_pose(path, s, lateral)
    c, si = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return (x + c * bb_loc[0] - si * bb_loc[1], y + si * bb_loc[0] + c * bb_loc[1], yaw, bb_ext[0], bb_ext[1])


def collision_time(inst: dict, path: dict, ego_bb: dict, tgt_bb: dict | None, t_brake: float | None,
                   t_max: float, step: float = 0.01) -> tuple[float | None, float, float]:
    """First time the ego box overlaps the target box, with the ego braking from t_brake.
    Returns (t or None, ego speed at t, relative speed at t). Ends when both are still or at t_max."""
    if tgt_bb is None:
        return None, 0.0, 0.0
    lat = target_lateral(inst)
    t = 0.0
    while t <= t_max + 1e-9:
        se, ve = ego_state(t, inst["v"], t_brake)
        st, vt = target_state(inst, t)
        if boxes_overlap(world_box(path, se, 0.0, ego_bb["loc"], ego_bb["ext"]),
                         world_box(path, st, lat, tgt_bb["loc"], tgt_bb["ext"])):
            return t, ve, ve - vt
        if ve <= 0 and vt <= 0:
            break
        t += step
    return None, 0.0, 0.0


def no_brake_end(inst: dict, path: dict, ego_bb: dict, tgt_bb: dict | None) -> float:
    """Duration of the drive-through pass: the no-brake collision time (S1-S3) or S0_LENGTH / v."""
    if inst["scenario"] == "S0":
        return S0_LENGTH / inst["v"]
    t, _, _ = collision_time(inst, path, ego_bb, tgt_bb, None, t_max=60.0)
    if t is None:
        raise RuntimeError(f"{inst['id']}: no collision without braking; the scenario is not a threat")
    return t


# ---------------------------------------------------------------- AEB rule
def triggers(dets: list[dict], v: float, ego_front: float) -> bool:
    """dets in the ego sensor frame (x forward, y right): car detections with x, y, l (length, m)."""
    th = threshold(v)
    for d in dets:
        if d["x"] > 0 and abs(d["y"]) <= CORRIDOR and d["x"] - d["l"] / 2 - ego_front <= th:
            return True
    return False


def outcome(inst: dict, path: dict, ego_bb: dict, tgt_bb: dict | None, trigger_frame: int | None,
            t_end: float) -> dict:
    t_brake = None if trigger_frame is None else trigger_frame * DT + T_LAT
    tc, ve, vrel = collision_time(inst, path, ego_bb, tgt_bb, t_brake, t_max=t_end + 30.0)
    stop_s = ego_state(1e6, inst["v"], t_brake)[0] if t_brake is not None else None
    return {"trigger_frame": trigger_frame, "t_brake": t_brake, "collision": tc is not None,
            "t_collision": tc, "impact_speed": ve if tc is not None else 0.0,
            "impact_rel_speed": vrel if tc is not None else 0.0, "stop_s": stop_s}
