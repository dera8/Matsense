#!/usr/bin/env python3
"""MATSENSE_PARTS: vehicle paint, glass and tyres from geometry, on an acquired sequence.

CARLA tags a whole vehicle as one object, so the profile applies one aggregated
coefficient (car 0.71) to paint, windows and tyres alike, although the calibration
measured them separately (paper, Fig. 11). This script assigns the part from the
point's position in its vehicle's bounding box (config/parts.yaml) and writes:

  modes/RAW             CARLA intensity
  modes/MATSENSE        the frozen profile, as make_modes.py (aggregated car)
  modes/MATSENSE_PARTS  as MATSENSE, but vehicle returns get the part coefficient
  modes/UNIFORM         control: I' = s * I, one scale per cloud, s = sum(MATSENSE_PARTS) / sum(RAW),
                        the same level as MATSENSE_PARTS with no material structure
  modes/PARTS_SHUFFLED  control: within each vehicle in each frame, the part
                        factors are permuted among its returns (same multiset per
                        vehicle, part geometry destroyed)
  labels/<frame>.npz    tag, matched, cls, obj (CARLA actor id or 0), part
                        (0 none, 1 paint, 2 glass, 3 tyre), local box coordinates
  manifest.json, checks.json

Only vehicle returns differ between MATSENSE and the two part modes; every other
return, every coordinate and the point order are identical (checked). The profile
file is read, never modified. Nominal condition only: no per-part rain ratio exists.

    python make_parts_mode.py --sequence ../data/seq_town03_001 --config ../config/phase1.yaml \
        --parts ../config/parts.yaml --out ../data/parts_town03_001
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from modes import classes_for, load_profile  # noqa: E402

from matsense_campaign.association import match_tags  # noqa: E402
from matsense_campaign.operator import factors  # noqa: E402

PART_NONE, PART_PAINT, PART_GLASS, PART_TYRE = 0, 1, 2, 3
PART_NAMES = {PART_PAINT: "car_paint", PART_GLASS: "car_glass", PART_TYRE: "car_tyre"}
MODES = ("RAW", "UNIFORM", "MATSENSE", "MATSENSE_PARTS", "PARTS_SHUFFLED")


def sha256_file(p: Path) -> str:
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def matched_obj(xyz: np.ndarray, sem: np.ndarray, tol_deg: float) -> np.ndarray:
    """ObjIdx of the semantic ray matched by match_tags (same tree, same tolerance)."""
    obj = np.zeros(xyz.shape[0], dtype=np.int64)
    if sem is None or len(sem) == 0:
        return obj
    sx = np.column_stack([sem["x"], sem["y"], sem["z"]]).astype(np.float64)
    tree = cKDTree(sx / np.maximum(np.linalg.norm(sx, axis=1, keepdims=True), 1e-9))
    u = xyz.astype(np.float64)
    u = u / np.maximum(np.linalg.norm(u, axis=1, keepdims=True), 1e-9)
    dist, idx = tree.query(u, k=1, distance_upper_bound=2.0 * math.sin(math.radians(tol_deg) / 2.0))
    ok = np.isfinite(dist)
    obj[ok] = sem["ObjIdx"][idx[ok]].astype(np.int64)
    return obj


def surface_nz(P: np.ndarray, rg: dict) -> np.ndarray:
    """|n_z| of the local surface at each point (PCA of neighbours), NaN where unknown."""
    nz = np.full(P.shape[0], np.nan)
    tree = cKDTree(P)
    for i, nb in enumerate(tree.query_ball_point(P, r=float(rg["normal_radius_m"]))):
        if len(nb) < int(rg["normal_min_points"]):
            continue
        Q = P[nb] - P[nb].mean(0)
        w, v = np.linalg.eigh(Q.T @ Q)               # ascending: w[0] smallest
        if w[1] < float(rg["normal_min_planarity"]) * w[2]:
            continue                                  # neighbours on one line: no plane
        nz[i] = abs(v[2, 0])
    return nz


def label_parts(xyz, tags, obj, actors, pc, stats=None):
    """Part per return and its box-local coordinates (x along the vehicle, z from the box bottom)."""
    if stats is None:
        stats = {}
    for k in ("tyre_from_wheels", "tyre_from_box_rule", "glass_removed_horizontal", "glass_normal_unknown"):
        stats.setdefault(k, 0)
    n = xyz.shape[0]
    part = np.zeros(n, dtype=np.int8)
    local = np.full((n, 3), np.nan, dtype=np.float32)
    inside = np.ones(n, dtype=bool)
    veh_tags = set(pc["vehicles"]["carla_tags"])
    r = pc["rules"]
    margin = float(pc["check"]["inside_box_margin_m"])
    by_id = {a["id"]: a for a in actors}
    for oid in np.unique(obj[np.isin(tags, list(veh_tags))]):
        a = by_id.get(int(oid))
        if a is None:
            continue                              # not a recorded actor: keeps the aggregated factor
        ex, ey, ez = a["bbox_extent"]
        if ex < float(pc["vehicles"]["min_extent_x_m"]):
            continue
        m = (obj == oid) & np.isin(tags, list(veh_tags))
        d = xyz[m].astype(np.float64) - np.asarray(a["bbox_centre_sensor"])
        psi = math.radians(a["yaw_sensor_deg"])
        c, s = math.cos(psi), math.sin(psi)
        xl = c * d[:, 0] + s * d[:, 1]            # local = R(psi)^T d, CARLA x-y plane
        yl = -s * d[:, 0] + c * d[:, 1]
        h = d[:, 2] + ez                          # height above the box bottom
        H = 2.0 * ez
        p = np.full(m.sum(), PART_PAINT, dtype=np.int8)
        rt, rg = r["tyre"], r["glass"]
        if a.get("wheels") and "wheel_r_margin_m" in rt:
            tyre = np.zeros(m.sum(), dtype=bool)
            for w in a["wheels"]:
                wd = np.asarray(w["centre_sensor"]) - np.asarray(a["bbox_centre_sensor"])
                wx, wy, wh = c * wd[0] + s * wd[1], -s * wd[0] + c * wd[1], wd[2] + ez
                tyre |= ((np.hypot(xl - wx, h - wh) <= w["radius_m"] + rt["wheel_r_margin_m"])
                         & (np.abs(yl - wy) <= rt["wheel_half_width_m"]))
            stats["tyre_from_wheels"] += int(m.sum())
        else:
            lo, hi = rt["axle_band_from_end_m"]
            tyre = ((h < rt["max_h_m"]) & (np.abs(xl) > ex - hi) & (np.abs(xl) < ex - lo)
                    & (np.abs(yl) > ey - rt["outer_band_m"]))
            stats["tyre_from_box_rule"] += int(m.sum())
        glass = (h > rg["min_h_frac"] * H) & (h < rg["max_h_frac"] * H)
        vt = np.unique(tags[m])
        if "carla_tags" in rg and not set(vt.tolist()) <= set(rg["carla_tags"]):
            glass[:] = False
        elif "max_abs_nz" in rg and glass.any():
            nz = surface_nz(np.c_[xl, yl, h], rg)
            flat = np.isfinite(nz) & (nz > rg["max_abs_nz"])
            stats["glass_removed_horizontal"] += int(np.sum(glass & flat))
            stats["glass_normal_unknown"] += int(np.sum(glass & ~np.isfinite(nz)))
            glass &= ~flat
        p[glass] = PART_GLASS
        p[tyre] = PART_TYRE
        part[m] = p
        local[m] = np.c_[xl, yl, h].astype(np.float32)
        inside[m] = ((np.abs(xl) <= ex + margin) & (np.abs(yl) <= ey + margin)
                     & (h >= -margin) & (h <= H + margin))
    return part, local, inside


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sequence", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--parts", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    import yaml
    cfg_path, parts_path = Path(args.config).resolve(), Path(args.parts).resolve()
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    pc = yaml.safe_load(parts_path.read_text(encoding="utf-8"))
    mcfg = cfg["modes"]
    if mcfg["condition"] != "nominal":
        raise SystemExit("MATSENSE_PARTS exists for the nominal condition only")
    prof_path = (cfg_path.parent / mcfg["profile"]).resolve()
    profile = load_profile(prof_path)
    tol = float(mcfg["tolerance_deg"])
    phi_max = profile.phi_max("nominal")
    f_part = {PART_NONE: np.nan}
    for k, name in PART_NAMES.items():
        f_part[k] = float(pc["beta_parts"][name]) / phi_max
    car_cls = profile.classes().index("car")

    root, out = Path(args.sequence), Path(args.out)
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    for m in MODES:
        (out / "modes" / m).mkdir(parents=True)
    (out / "labels").mkdir()
    rng = np.random.default_rng(args.seed)
    rule_stats = {}

    per_frame, checks = [], {"geometry": "by construction: one xyz array is written to every mode",
                             "non_vehicle_identical": True,
                             "shuffle_multiset_per_vehicle": True, "inside_box_fail": 0,
                             "labelled": 0}
    for fpath in sorted((root / "frames").glob("*.npz")):
        name = fpath.stem
        d = np.load(fpath, allow_pickle=False)
        xyz, I = d["raw_xyz"], d["raw_intensity"].astype(np.float64)
        tags, matched = match_tags(xyz, d["sem"], tol)
        obj = matched_obj(xyz, d["sem"], tol)
        cls = classes_for(tags, matched, profile)
        actors = json.loads((root / "actors" / f"{name}.json").read_text())
        part, local, inside = label_parts(xyz, tags, obj, actors, pc, rule_stats)
        part[~matched] = PART_NONE

        f = factors(profile, "nominal", cls)
        fp = f.copy()
        lab = part > 0
        fp[lab] = np.array([f_part[int(k)] for k in part[lab]])
        fs = fp.copy()
        for oid in np.unique(obj[lab]):
            idx = np.flatnonzero(lab & (obj == oid))
            fs[idx] = fp[idx][rng.permutation(idx.size)]
            if not np.array_equal(np.sort(fs[idx]), np.sort(fp[idx])):
                checks["shuffle_multiset_per_vehicle"] = False

        s_uni = float((fp * I).sum() / I.sum()) if I.sum() > 0 else 1.0
        ints = {"RAW": I, "UNIFORM": s_uni * I, "MATSENSE": f * I, "MATSENSE_PARTS": fp * I,
                "PARTS_SHUFFLED": fs * I}
        if not np.array_equal(ints["MATSENSE"][~lab], ints["MATSENSE_PARTS"][~lab]):
            checks["non_vehicle_identical"] = False
        if np.any(cls[lab] != car_cls):
            checks["non_vehicle_identical"] = False   # a labelled point must be a car-class point
        xyz32 = np.asarray(xyz, dtype=np.float32)
        for m in MODES:
            np.savez_compressed(out / "modes" / m / f"{name}.npz", xyz=xyz32,
                                intensity=np.clip(ints[m], 0.0, 1.0).astype(np.float32))
        np.savez_compressed(out / "labels" / f"{name}.npz", tag=tags.astype(np.int32), matched=matched,
                            cls=cls.astype(np.int32), obj=obj.astype(np.int64), part=part, local=local)
        checks["inside_box_fail"] += int(np.sum(lab & ~inside))
        checks["labelled"] += int(lab.sum())
        cnt = {PART_NAMES[k]: int(np.sum(part == k)) for k in PART_NAMES}
        veh = int(np.sum(cls == car_cls))
        per_frame.append({"frame": name, "n": int(xyz.shape[0]), "vehicle_class": veh,
                          "labelled": int(lab.sum()), **cnt,
                          "n_vehicles": int(np.unique(obj[lab]).size),
                          "mean_f_vehicle_matsense": float(f[lab].mean()) if lab.any() else None,
                          "mean_f_vehicle_parts": float(fp[lab].mean()) if lab.any() else None,
                          "level_ratio_parts_vs_matsense": float((fp * I).sum() / (f * I).sum())})
        print(f"  {name}: vehicle={veh} labelled={int(lab.sum())} paint={cnt['car_paint']} "
              f"glass={cnt['car_glass']} tyre={cnt['car_tyre']} vehicles={per_frame[-1]['n_vehicles']}",
              flush=True)

    here = Path(__file__).resolve().parent
    manifest = {
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "source": {"sequence": str(root.resolve()), "manifest_sha256": sha256_file(root / "manifest.json")},
        "profile": {"path": str(prof_path), "name": profile.name, "sha256": profile.sha256,
                    "phi_max_nominal": phi_max, "f_car_aggregated": profile.factor_table("nominal")["car"]},
        "parts": {"config": str(parts_path), "sha256": sha256_file(parts_path),
                  "f_part": {PART_NAMES[k]: f_part[k] for k in PART_NAMES}},
        "code_sha256": {p.name: sha256_file(p) for p in sorted(here.glob("*.py"))},
        "config_sha256": sha256_file(cfg_path), "seed": args.seed, "modes": list(MODES),
        "frames": per_frame,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    checks["rule_stats"] = rule_stats
    checks["inside_box_fail_frac"] = checks["inside_box_fail"] / max(checks["labelled"], 1)
    (out / "checks.json").write_text(json.dumps(checks, indent=1))
    print(json.dumps(checks, indent=1))
    print(f"\n  {len(per_frame)} frames -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
