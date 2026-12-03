#!/usr/bin/env python3
"""Check B on the reconstructed street (config/twin_check_plan.md): simulated scans at the real sensor poses.

PCLA env, CARLA server with the map `fortiss` opened by hand (never loaded from here). For each real scan of
<real>/<stem>.npz (twin_extract.py), a ray-cast and a semantic LiDAR are placed at the real sensor pose and
ticked; each real return is matched to the simulated ray nearest in direction (within 0.3 deg) and kept if
the ranges agree within max(0.15 m, 1 % of range). Writes <out>/<stem>.npz and refuses to overwrite.

    python twin_simulate.py --real ../data/twin_check/real --out ../data/twin_check/sim [--bags STEM ...] [--scans N]
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "phase1"))
from acquire_sequence import SEM_DTYPE  # noqa: E402
from modes import CAMPAIGN  # noqa: E402,F401
from matsense_campaign.association import match_tags  # noqa: E402

MAP = "fortiss"
DT = 0.1
LIDAR = {"channels": 128, "range": 100, "points_per_second": 128 * 3600 * 10, "rotation_frequency": 10,
         "upper_fov": 15.0, "lower_fov": -25.0, "atmosphere_attenuation_rate": 0.004,
         "dropoff_general_rate": 0.0, "dropoff_intensity_limit": 1.0, "dropoff_zero_intensity": 0.0,
         "noise_stddev": 0.0}
MATCH_DEG, DR_ABS, DR_REL = 0.3, 0.15, 0.01
TAG_TOL_DEG = 0.40
RMIN, RMAX = 3.0, 60.0


def unit(v):
    return v / np.linalg.norm(v, axis=1, keepdims=True)


def rotation_from_matrix(carla, R):
    """carla.Rotation whose CARLA matrix equals R (checked with CARLA's own get_matrix)."""
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    best = None
    for pitch in (math.degrees(math.atan2(R[2, 0], math.hypot(R[0, 0], R[1, 0]))),
                  -math.degrees(math.atan2(R[2, 0], math.hypot(R[0, 0], R[1, 0])))):
        r0 = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        for roll in (r0, -r0):
            rot = carla.Rotation(pitch=pitch, yaw=yaw, roll=roll)
            M = np.array(carla.Transform(carla.Location(), rot).get_matrix())[:3, :3]
            err = float(np.abs(M - R).max())
            if best is None or err < best[1]:
                best = (rot, err)
    return best


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--bags", nargs="*", default=None)
    ap.add_argument("--scans", type=int, default=None, help="only the first N scans of each bag (G3)")
    ap.add_argument("--registration", type=Path, default=None,
                    help="registration.json from twin_register.py (amendment 4): applied to every pose")
    args = ap.parse_args()
    reg = json.loads(args.registration.read_text()) if args.registration else None
    if reg:
        th = math.radians(reg["theta_deg"]); c = np.array(reg["pivot"]); t = np.array(reg["t"])
        Qr = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        Q3 = np.eye(3); Q3[:2, :2] = Qr
    import carla
    client = carla.Client("127.0.0.1", 2000); client.set_timeout(60.0)
    if client.get_client_version() != client.get_server_version():
        raise SystemExit(f"STOP: carla client {client.get_client_version()} != server {client.get_server_version()}")
    world = client.get_world()
    if world.get_map().name.split("/")[-1] != MAP:
        raise SystemExit(f"STOP: open {MAP} in CARLA; this script never loads a map")
    m = world.get_map()
    stems = args.bags or sorted(p.stem for p in args.real.glob("*.npz"))
    args.out.mkdir(parents=True, exist_ok=True)

    original = world.get_settings()
    st = world.get_settings(); st.synchronous_mode = True; st.fixed_delta_seconds = DT
    sensors, qs = [], {}
    try:
        world.apply_settings(st)
        bpl = world.get_blueprint_library()
        for kind in ("ray_cast", "ray_cast_semantic"):
            bp = bpl.find(f"sensor.lidar.{kind}")
            for k, v in LIDAR.items():
                if bp.has_attribute(k):
                    bp.set_attribute(k, str(v))
            s = world.spawn_actor(bp, carla.Transform(carla.Location(0, 0, 500)))
            q = queue.Queue(); s.listen(q.put); sensors.append(s); qs[kind] = (s, q)

        def take(q, frame, timeout=30.0):
            end = time.time() + timeout
            while time.time() < end:
                msg = q.get(timeout=max(0.01, end - time.time()))
                if msg.frame == frame:
                    return msg
            raise TimeoutError(f"sensor data for frame {frame} not received")

        for _ in range(3):
            world.tick()
        chord = 2.0 * math.sin(math.radians(MATCH_DEG) / 2.0)
        for stem in stems:
            dst = args.out / f"{stem}.npz"
            if dst.exists():
                print(f"[skip] {dst} exists", flush=True); continue
            d = np.load(args.real / f"{stem}.npz")
            meta = json.loads(str(d["meta"]))
            off = d["offsets"]
            h_med = float(np.median([s["ground"]["height"] for s in meta["scans"]]))
            n_scans = len(meta["scans"]) if args.scans is None else min(args.scans, len(meta["scans"]))
            IDX, SI, ST, SM, SR, DR, SCAN = [], [], [], [], [], [], []
            per_scan = []
            t0 = time.time()
            for k in range(n_scans):
                sc = meta["scans"][k]
                x, y, _ = sc["pos"]
                Rc = np.array(sc["R_carla"])
                if reg:
                    x, y = (np.array([x, y]) - c) @ Qr.T + c + t
                    x, y = float(x), float(y)
                    Rc = Q3 @ Rc
                wp = m.get_waypoint(carla.Location(x, y, 0.0), project_to_road=True, lane_type=carla.LaneType.Any)
                zw = wp.transform.location.z if wp else 0.0
                gp = world.ground_projection(carla.Location(x, y, zw + 2.5), 10.0)
                zg, gsrc = (gp.location.z, "ground_projection") if gp is not None else (zw, "waypoint")
                rot, rerr = rotation_from_matrix(carla, Rc)
                if rerr > 1e-3:
                    raise SystemExit(f"STOP: rotation not representable ({rerr:.2e}) in {stem} scan {k}")
                tr = carla.Transform(carla.Location(x, y, zg + h_med), rot)
                for s, _ in qs.values():
                    s.set_transform(tr)
                world.tick()
                frame = world.tick()
                raw = take(qs["ray_cast"][1], frame); sem = take(qs["ray_cast_semantic"][1], frame)
                pts = np.frombuffer(raw.raw_data, dtype=np.float32).reshape(-1, 4)
                semd = np.frombuffer(sem.raw_data, dtype=SEM_DTYPE)
                sxyz, sint = pts[:, :3].astype(np.float64), pts[:, 3]
                tags, matched = match_tags(sxyz, semd, TAG_TOL_DEG)
                sr = np.linalg.norm(sxyz, axis=1)
                rxyz = d["xyz"][off[k]:off[k + 1]].astype(np.float64)
                rr = np.linalg.norm(rxyz, axis=1)
                dist, j = cKDTree(unit(sxyz)).query(unit(rxyz), k=1, distance_upper_bound=chord)
                hit = np.isfinite(dist)
                jj = np.where(hit, j, 0)
                dr = np.where(hit, sr[jj] - rr, np.inf)
                ok = hit & (np.abs(dr) <= np.maximum(DR_ABS, DR_REL * rr))
                band = (sr >= RMIN) & (sr <= RMAX)
                IDX.append((off[k] + np.flatnonzero(ok)).astype(np.int64))
                SI.append(sint[jj[ok]].astype(np.float32)); ST.append(tags[jj[ok]].astype(np.uint8))
                SM.append(matched[jj[ok]]); SR.append(sr[jj[ok]].astype(np.float32))
                DR.append(dr[ok].astype(np.float32)); SCAN.append(np.full(ok.sum(), k, np.int32))
                per_scan.append({"k": k, "z_ground": zg, "z_source": gsrc, "rot": [rot.pitch, rot.yaw, rot.roll],
                                 "rot_err": rerr, "n_real": int(len(rr)), "n_dir_hit": int(hit.sum()),
                                 "n_matched": int(ok.sum()),
                                 "median_abs_dr_dir_hit": float(np.median(np.abs(dr[hit]))) if hit.any() else None,
                                 "median_abs_dr_matched": float(np.median(np.abs(dr[ok]))) if ok.any() else None,
                                 "n_sim_band": int(band.sum()),
                                 "sim_band_tags": {int(t): int(c) for t, c in zip(*np.unique(tags[band & matched], return_counts=True))},
                                 "n_sim_band_unmatched": int((band & ~matched).sum())})
            np.savez(dst, real_index=np.concatenate(IDX), sim_intensity=np.concatenate(SI),
                     sim_tag=np.concatenate(ST), sim_matched=np.concatenate(SM), sim_range=np.concatenate(SR),
                     dr=np.concatenate(DR), scan=np.concatenate(SCAN),
                     meta=json.dumps({"bag": stem, "h_median": h_med, "lidar": LIDAR, "match_deg": MATCH_DEG,
                                      "dr_abs": DR_ABS, "dr_rel": DR_REL, "tag_tol_deg": TAG_TOL_DEG,
                                      "carla_version": client.get_server_version(), "map": m.name,
                                      "registration": reg and {k: reg[k] for k in ("theta_deg", "pivot", "t")},
                                      "scans": per_scan, "created": time.strftime("%Y-%m-%d %H:%M:%S")}))
            nr = sum(p["n_real"] for p in per_scan); nm = sum(p["n_matched"] for p in per_scan)
            print(f"{stem}: {n_scans} scans, matched {nm}/{nr} ({100 * nm / max(nr, 1):.1f} %), "
                  f"{time.time() - t0:.0f} s", flush=True)
        return 0
    finally:
        for s in sensors:
            try:
                s.stop(); s.destroy()
            except Exception:
                pass
        try:
            world.tick()
        except Exception:
            pass
        world.apply_settings(original)


if __name__ == "__main__":
    sys.exit(main())
