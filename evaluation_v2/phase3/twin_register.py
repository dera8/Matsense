#!/usr/bin/env python3
"""Amendment 4 of config/twin_check_plan.md: one rigid 2-D registration of the bag poses to the fortiss mesh.

PCLA env, `fortiss` open. From the excluded "nominal" bags (<root>/registration_real, not in the test set),
every 4th scan: a simulated cloud at the unregistered pose gives mesh points in the world; the real
above-ground points (0.3-4 m above the sensor's ground, range < 40 m) are registered to them in x-y by a
coarse grid then trimmed ICP. Geometry only, never intensity. Writes <root>/registration.json (refuses to
overwrite):  p' = Q(theta) (p - c) + c + t  on CARLA world x, y; headings rotate by theta.

    python twin_register.py ../data/twin_check
"""
from __future__ import annotations

import json
import math
import queue
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from twin_simulate import DT, LIDAR, MAP, rotation_from_matrix  # noqa: E402

EVERY = 4
ICP_THR = (2.0, 1.0, 0.6, 0.4, 0.3, 0.3, 0.3, 0.3)


def Q(th):
    return np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])


def apply(p, th, c, t):
    return (p - c) @ Q(th).T + c + t


def main() -> int:
    root = Path(sys.argv[1])
    out = root / "registration.json"
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    import carla
    client = carla.Client("127.0.0.1", 2000); client.set_timeout(60.0)
    if client.get_client_version() != client.get_server_version():
        raise SystemExit("STOP: carla client/server version mismatch")
    world = client.get_world()
    if world.get_map().name.split("/")[-1] != MAP:
        raise SystemExit(f"STOP: open {MAP} in CARLA; this script never loads a map")
    m = world.get_map()
    original = world.get_settings()
    st = world.get_settings(); st.synchronous_mode = True; st.fixed_delta_seconds = DT
    REAL, MESH, per = [], [], []
    s = None
    try:
        world.apply_settings(st)
        bp = world.get_blueprint_library().find("sensor.lidar.ray_cast")
        for k, v in LIDAR.items():
            if bp.has_attribute(k):
                bp.set_attribute(k, str(v))
        s = world.spawn_actor(bp, carla.Transform(carla.Location(0, 0, 500)))
        q = queue.Queue(); s.listen(q.put)
        for _ in range(3):
            world.tick()
        for f in sorted((root / "registration_real").glob("*.npz")):
            d = np.load(f); meta = json.loads(str(d["meta"])); off = d["offsets"]
            h = float(np.median([x["ground"]["height"] for x in meta["scans"]]))
            for k in range(0, len(meta["scans"]), EVERY):
                sc = meta["scans"][k]
                x, y, _ = sc["pos"]
                wp = m.get_waypoint(carla.Location(x, y, 0.0), project_to_road=True, lane_type=carla.LaneType.Any)
                zw = wp.transform.location.z if wp else 0.0
                gp = world.ground_projection(carla.Location(x, y, zw + 2.5), 10.0)
                zg = gp.location.z if gp is not None else zw
                R = np.array(sc["R_carla"]); rot, _ = rotation_from_matrix(carla, R)
                s.set_transform(carla.Transform(carla.Location(x, y, zg + h), rot))
                world.tick(); fr = world.tick()
                while True:
                    msg = q.get(timeout=30)
                    if msg.frame == fr:
                        break
                sim = np.frombuffer(msg.raw_data, np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
                M = np.array(msg.transform.get_matrix())
                sa = sim[(sim[:, 2] > -h + 0.3) & (sim[:, 2] < -h + 4.0)]
                MESH.append(sa @ M[:3, :3].T + M[:3, 3])
                real = d["xyz"][off[k]:off[k + 1]].astype(np.float64)
                ra = real[(real[:, 2] > -h + 0.3) & (real[:, 2] < -h + 4.0) & (np.linalg.norm(real[:, :2], axis=1) < 40)]
                ra = ra[:: max(1, len(ra) // 3000)]
                REAL.append(ra @ R.T + np.array([x, y, zg + h]))
                per.append({"bag": f.stem, "k": k, "x": x, "y": y, "n_real": len(ra)})
    finally:
        if s is not None:
            s.stop(); s.destroy()
        try:
            world.tick()
        except Exception:
            pass
        world.apply_settings(original)

    mesh = np.vstack(MESH)[:, :2]
    _, first = np.unique(np.floor(mesh / 0.1).astype(np.int64), axis=0, return_index=True)
    mesh = mesh[first]
    tree = cKDTree(mesh)
    scan_id = np.concatenate([np.full(len(r), i) for i, r in enumerate(REAL)])
    P = np.vstack(REAL)[:, :2]
    c = np.mean([[p["x"], p["y"]] for p in per], axis=0)

    def frac(th, t, thr=0.3, sub=1):
        dd, _ = tree.query(apply(P[::sub], th, c, t), k=1)
        return float(np.mean(dd < thr))

    best = (frac(0.0, np.zeros(2), sub=10), 0.0, np.zeros(2))
    for thd in np.arange(-4.0, 4.01, 0.5):
        for tx in np.arange(-6, 6.01, 0.5):
            for ty in np.arange(-6, 6.01, 0.5):
                f_ = frac(math.radians(thd), np.array([tx, ty]), sub=20)
                if f_ > best[0]:
                    best = (f_, math.radians(thd), np.array([tx, ty]))
    th, t = best[1], best[2]
    for thr in ICP_THR:
        A = apply(P, th, c, t)
        dd, j = tree.query(A, k=1)
        ok = dd < thr
        src, dst = A[ok] - c, mesh[j[ok]] - c
        ms, md = src.mean(0), dst.mean(0)
        H = (src - ms).T @ (dst - md)
        U, _, Vt = np.linalg.svd(H)
        Rd = Vt.T @ U.T
        if np.linalg.det(Rd) < 0:
            Vt[-1] *= -1; Rd = Vt.T @ U.T
        # A = Q(th)(P - c) + c + t; the step maps A -> Rd (A - c - ms) + c + md, so
        # th' = th + dth and t' = Rd (t - ms) + md
        th = th + math.atan2(Rd[1, 0], Rd[0, 0])
        t = Rd @ (t - ms) + md
    dd, _ = tree.query(apply(P, th, c, t), k=1)
    dd0, _ = tree.query(P, k=1)
    by_bag = {}
    for i, p in enumerate(per):
        sel = scan_id == i
        by_bag.setdefault(p["bag"], []).append(float(np.mean(dd[sel] < 0.3)))
    res = {"theta_deg": math.degrees(th), "pivot": c.tolist(), "t": t.tolist(), "n_scans": len(per),
           "n_points": int(len(P)), "inlier_0.3m_before": float(np.mean(dd0 < 0.3)),
           "inlier_0.3m_after": float(np.mean(dd < 0.3)), "median_nn_after_m": float(np.median(dd)),
           "grid_best": {"frac": best[0], "theta_deg": math.degrees(best[1]), "t": best[2].tolist()},
           "per_bag_mean_inlier": {b: float(np.mean(v)) for b, v in by_bag.items()},
           "per_scan_inlier": [dict(p, inlier=float(np.mean(dd[scan_id == i] < 0.3))) for i, p in enumerate(per)],
           "bags": sorted(by_bag), "every": EVERY, "created": time.strftime("%Y-%m-%d %H:%M:%S")}
    out.write_text(json.dumps(res, indent=1))
    print({k: res[k] for k in ("theta_deg", "t", "inlier_0.3m_before", "inlier_0.3m_after", "median_nn_after_m",
                               "per_bag_mean_inlier")})
    return 0


if __name__ == "__main__":
    sys.exit(main())
