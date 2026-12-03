#!/usr/bin/env python3
"""Check B on the reconstructed street (config/twin_check_plan.md): real scans and sensor poses from a bag.

Runs in the fortiss_bags venv (rosbags, numpy, scipy; no ROS). Per bag, one VLP-32 scan every 2 m of travel,
points 3-60 m, deskewed to the end of the turn with the 92 Hz /odom, expressed in the CARLA sensor frame
(x forward, y right, z up). Writes <out>/<stem>.npz and refuses to overwrite.

Timing (amendment 1 of the plan): the Velodyne header stamps are regular but about 107 s ahead of /odom; the
per-bag offset is the median of (header stamp - bag receive time), and scan time = header stamp - offset.
Each point's `time` field (-0.2..0 s) is relative to the header stamp.

    .venv/Scripts/python twin_extract.py <bag> --out ../PCLA/Matsense/evaluation_v2/data/twin_check/real
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

OX, OY = 692903.85, 5339004.67       # fortiss OpenDRIVE offset (UTM 32)
STEP_M, RMIN, RMAX = 2.0, 3.0, 60.0
S = np.diag([1.0, -1.0, 1.0])        # ROS (right-handed, y left) <-> CARLA (left-handed, y right)
DT = np.dtype({"names": ["x", "y", "z", "i", "ring", "time"],
               "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
               "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 22})


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf(t, q):
    T = np.eye(4); T[:3, :3] = quat_to_R(*q); T[:3, 3] = t
    return T


def ground(p):
    """Plane z = ax + by + c in the sensor frame (as analyze_bag.py); returns (a, b, c, height above it)."""
    near = np.linalg.norm(p[:, :2], axis=1) < 20
    # the sensor is fixed on the roof (~1.7 m): search the asphalt peak only in -2.5..-1.2 m, otherwise a wall
    # or a parked car next to the vehicle can be the tallest bin
    hist, edges = np.histogram(p[near, 2], bins=np.arange(-2.5, -1.2, 0.05))
    z0 = edges[np.argmax(hist)] + 0.025
    g = near & (np.abs(p[:, 2] - z0) < 0.25)
    coef = np.array([0.0, 0.0, z0])
    for _ in range(2):
        A = np.c_[p[g, 0], p[g, 1], np.ones(g.sum())]
        coef, *_ = np.linalg.lstsq(A, p[g, 2], rcond=None)
        g = near & (np.abs(p[:, 2] - (p[:, :2] @ coef[:2] + coef[2])) < 0.15)
    a, b, c = coef
    return float(a), float(b), float(c), float(-c / np.sqrt(a * a + b * b + 1)), int(g.sum())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    stem = a.bag.stem
    dst = a.out / f"{stem}.npz"
    if dst.exists():
        raise SystemExit(f"{dst} exists: refusing to overwrite")
    a.out.mkdir(parents=True, exist_ok=True)

    with AnyReader([a.bag]) as r:
        conns = {c.topic: c for c in r.connections}
        static = {}
        for c, _, raw in r.messages(connections=[conns["/tf_static"]]):
            for tr in r.deserialize(raw, c.msgtype).transforms:
                tt, q = tr.transform.translation, tr.transform.rotation
                static[(tr.header.frame_id, tr.child_frame_id)] = tf([tt.x, tt.y, tt.z], [q.x, q.y, q.z, q.w])
        T_lv = static[("localization", "imar")] @ static[("imar", "velodyne32")]
        T_lv_inv = np.linalg.inv(T_lv)

        od = []
        for c, t, raw in r.messages(connections=[conns["/odom"]]):
            m = r.deserialize(raw, c.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            od.append([t * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        od = np.array(od)
        od_R = np.stack([quat_to_R(*row[4:8]) for row in od])

        def pose_T(t):
            k = int(np.clip(np.searchsorted(od[:, 0], t), 1, len(od) - 1))
            w = np.clip((t - od[k - 1, 0]) / max(od[k, 0] - od[k - 1, 0], 1e-9), 0, 1)
            T = np.eye(4); T[:3, 3] = (1 - w) * od[k - 1, 1:4] + w * od[k, 1:4]
            T[:3, :3] = od_R[k if w >= 0.5 else k - 1]
            return T

        vc = conns["/velodyne_points"]
        # pass 1, stamps only: a ROS1 message starts with the header (uint32 seq, sec, nsec), no deserialization
        stamps = []
        for c, t, raw in r.messages(connections=[vc]):
            sec, nsec = np.frombuffer(bytes(raw[4:12]), "<u4")
            stamps.append((t * 1e-9, sec + nsec * 1e-9))
        stamps = np.array(stamps)
        offset = float(np.median(stamps[:, 1] - stamps[:, 0]))
        t_scan = stamps[:, 1] - offset

        keep, last = [], None
        for i, ts in enumerate(t_scan):
            if ts < od[0, 0] or ts > od[-1, 0]:
                continue
            xy = pose_T(ts)[:2, 3]
            if last is None or np.linalg.norm(xy - last) >= STEP_M:
                keep.append(i); last = xy
        keep_set = set(keep)

        P, I, RING, off, meta = [], [], [], [0], []
        for i, (c, t, raw) in enumerate(r.messages(connections=[vc])):
            if i not in keep_set:
                continue
            m = r.deserialize(raw, c.msgtype)
            arr = np.frombuffer(bytes(m.data), dtype=DT, count=m.width * m.height)
            p = np.stack([arr["x"], arr["y"], arr["z"]], 1).astype(np.float64)
            ok = np.isfinite(p).all(1)
            rng = np.linalg.norm(p, axis=1)
            ok &= (rng >= RMIN) & (rng <= RMAX)
            arr, p = arr[ok], p[ok]
            gnd = ground(p)
            ts = t_scan[i]
            T_ref = pose_T(ts) @ T_lv
            T_ref_inv = np.linalg.inv(T_ref)
            # deskew: points binned by their own time (odom at 92 Hz, 10 ms bins are finer than its step)
            tb = np.round(arr["time"] / 0.01).astype(int)
            q = np.empty_like(p)
            for b in np.unique(tb):
                sel = tb == b
                M = T_ref_inv @ pose_T(ts + b * 0.01) @ T_lv
                q[sel] = p[sel] @ M[:3, :3].T + M[:3, 3]
            R_w = T_ref[:3, :3]
            pos = T_ref[:3, 3]
            P.append((q @ S.T).astype(np.float32))
            I.append(np.clip(np.round(arr["i"]), 0, 255).astype(np.uint8))
            RING.append(arr["ring"].astype(np.uint8))
            off.append(off[-1] + len(q))
            meta.append({"scan_index": i, "t": ts - od[0, 0],
                         "pos": [pos[0] - OX, -(pos[1] - OY), pos[2]],
                         "R_carla": (S @ R_w @ S).tolist(),
                         "ground": {"a": gnd[0], "b": gnd[1], "c": gnd[2], "height": gnd[3], "inliers": gnd[4]},
                         "n": int(len(q))})

    np.savez(dst, xyz=np.vstack(P), intensity=np.concatenate(I), ring=np.concatenate(RING),
             offsets=np.array(off, np.int64), meta=json.dumps({
                 "bag": a.bag.name, "header_minus_receive_s": offset, "n_scans_total": len(stamps),
                 "step_m": STEP_M, "range_m": [RMIN, RMAX], "scans": meta}))
    print(f"{stem}: {len(meta)} scans of {len(stamps)}, {off[-1]} points, offset {offset:.3f} s, "
          f"sensor height median {np.median([m['ground']['height'] for m in meta]):.2f} m", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
