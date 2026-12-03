#!/usr/bin/env python3
"""Validate the vehicle part rules (config/parts.yaml) on a sequence from acquire_parts_check.py.

1. Tyre, against CARLA's own wheels: a vehicle return is a reference tyre point if it
   lies inside the wheel cylinder (radius + --r-margin, half width --half-width around
   the wheel centre along the axle). Reports precision and recall of the tyre rule.
2. Glass, for inspection: every labelled return is drawn on the RGB frame (same mount,
   identity rotation, exact pinhole), paint yellow, glass cyan, tyre magenta, and one
   crop per vehicle is saved. CARLA has no glass ground truth; this is a visual check.

Writes <sequence>/parts_check/ (new; refuses to overwrite): tyre.json, crops/, sheets/.

    python check_parts.py ../data/seq_town03_parts_001 --config ../config/phase1.yaml --parts ../config/parts.yaml
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from make_parts_mode import PART_GLASS, PART_PAINT, PART_TYRE, label_parts, matched_obj  # noqa: E402
from modes import classes_for, load_profile  # noqa: E402

from matsense_campaign.association import match_tags  # noqa: E402

COL = {PART_PAINT: (255, 210, 0), PART_GLASS: (0, 230, 255), PART_TYRE: (255, 0, 255)}


def to_local(p, a):
    d = np.atleast_2d(np.asarray(p, dtype=np.float64)) - np.asarray(a["bbox_centre_sensor"])
    psi = math.radians(a["yaw_sensor_deg"])
    c, s = math.cos(psi), math.sin(psi)
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2] + a["bbox_extent"][2]]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sequence")
    ap.add_argument("--config", required=True)
    ap.add_argument("--parts", required=True)
    ap.add_argument("--r-margin", type=float, default=0.05)
    ap.add_argument("--half-width", type=float, default=0.25)
    ap.add_argument("--min-points", type=int, default=40, help="crop only vehicles with this many returns")
    args = ap.parse_args()

    root = Path(args.sequence)
    out = root / "parts_check"
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    (out / "crops").mkdir(parents=True)
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    pc = yaml.safe_load(Path(args.parts).read_text(encoding="utf-8"))
    profile = load_profile((Path(args.config).resolve().parent / cfg["modes"]["profile"]).resolve())
    tol = float(cfg["modes"]["tolerance_deg"])
    cam = json.loads((root / "manifest.json").read_text())["camera"]
    W, H = cam["w"], cam["h"]
    f = (W / 2) / math.tan(math.radians(cam["fov_deg"] / 2))

    import copy
    pc_box = copy.deepcopy(pc)
    pc_box["rules"]["tyre"].pop("wheel_r_margin_m", None)
    stats = {}
    tp = fp = fn = tn = 0
    per_vehicle, units = [], set()
    crops = []
    for fpath in sorted((root / "frames").glob("*.npz")):
        name = fpath.stem
        d = np.load(fpath)
        xyz = d["raw_xyz"].astype(np.float64)
        tags, matched = match_tags(xyz, d["sem"], tol)
        obj = matched_obj(xyz, d["sem"], tol)
        _ = classes_for(tags, matched, profile)
        actors = json.loads((root / "actors" / f"{name}.json").read_text())
        part, local, _inside = label_parts(xyz, tags, obj, actors, pc, stats)
        part[~matched] = 0
        # the tyre metric scores the BOX rule (the fallback) against the wheels
        part_box, _, _ = label_parts(xyz, tags, obj, actors, pc_box)
        part_box[~matched] = 0
        img = Image.open(root / "rgb" / f"{name}.png").convert("RGB")
        draw = ImageDraw.Draw(img)
        for a in actors:
            m = (obj == a["id"]) & (part > 0)
            if not m.any() or not a.get("wheels"):
                continue
            units.update(w["unit_cm"] for w in a["wheels"])
            L = local[m].astype(np.float64)
            ref = np.zeros(m.sum(), dtype=bool)
            for w in a["wheels"]:
                c = to_local(w["centre_sensor"], a)[0]
                ref |= ((np.hypot(L[:, 0] - c[0], L[:, 2] - c[2]) <= w["radius_m"] + args.r_margin)
                        & (np.abs(L[:, 1] - c[1]) <= args.half_width))
            rule = part_box[m] == PART_TYRE
            tp += int(np.sum(rule & ref)); fp += int(np.sum(rule & ~ref))
            fn += int(np.sum(~rule & ref)); tn += int(np.sum(~rule & ~ref))
            per_vehicle.append({"frame": name, "id": a["id"], "type": a["type"], "n": int(m.sum()),
                                "ref_tyre": int(ref.sum()), "rule_tyre": int(rule.sum()),
                                "both": int(np.sum(rule & ref)),
                                "glass": int(np.sum(part[m] == PART_GLASS))})
            # projection: camera at the LiDAR mount, identity rotation (x forward, y right, z up)
            P = xyz[m]
            fwd = P[:, 0] > 0.5
            u = W / 2 + f * P[fwd, 1] / P[fwd, 0]
            v = H / 2 - f * P[fwd, 2] / P[fwd, 0]
            for uu, vv, k in zip(u, v, part[m][fwd]):
                draw.ellipse([uu - 2, vv - 2, uu + 2, vv + 2], fill=COL[int(k)])
            if fwd.sum() >= args.min_points:
                pad = 30
                box = (max(0, int(u.min()) - pad), max(0, int(v.min()) - pad),
                       min(W, int(u.max()) + pad), min(H, int(v.max()) + pad))
                if box[2] - box[0] > 20 and box[3] - box[1] > 20:
                    crops.append((name, a["id"], a["type"], box))
        img.save(out / f"overlay_{name}.jpg", quality=88)
        for (n_, aid, typ, box) in [c for c in crops if c[0] == name]:
            img.crop(box).save(out / "crops" / f"{name}_{aid}_{typ.split('.')[-1]}.jpg", quality=90)

    prec = tp / (tp + fp) if tp + fp else float("nan")
    rec = tp / (tp + fn) if tp + fn else float("nan")
    res = {"tyre_rule_vs_carla_wheels": {"tp": tp, "fp": fp, "fn": fn, "tn": tn,
                                         "precision": prec, "recall": rec,
                                         "r_margin_m": args.r_margin, "half_width_m": args.half_width},
           "wheel_units_cm": sorted(units), "rule_stats": stats, "per_vehicle": per_vehicle, "n_crops": len(crops)}
    (out / "tyre.json").write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != "per_vehicle"}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
