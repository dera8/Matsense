#!/usr/bin/env python3
"""Geometric vehicle parts (config/parts.yaml) against SAM 3 masks of the same CARLA frames.

Input: a sequence from acquire_parts_check.py (camera at the LiDAR mount, identity rotation, so a
return projects exactly onto the pixel the camera saw along the same ray) and the SAM 3 masks of its
rgb/ frames from generate_sam3_masks_hierarchical.py (<masks>/<class>/<frame>.png).

For every labelled vehicle return: SAM 3 part = car_glass / car_tire / car_paint by the mask of its
pixel, or "outside" when the pixel is in no car mask. Reports the confusion matrix (rule x SAM 3),
per-part agreement, and SAM 3's own tyre accuracy against CARLA's wheels (the one exact reference).
Writes <masks>/compare.json (refuses to overwrite).

    python compare_sam3_parts.py ../data/seq_town03_parts_full_001 --masks ../data/sam3_town03_parts_full_001 \
        --config ../config/phase1.yaml --parts ../config/parts.yaml
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "phase1"))
from make_parts_mode import PART_GLASS, PART_PAINT, PART_TYRE, label_parts, matched_obj  # noqa: E402
from modes import load_profile  # noqa: E402

from matsense_campaign.association import match_tags  # noqa: E402

NAMES = {PART_PAINT: "paint", PART_GLASS: "glass", PART_TYRE: "tyre"}
SAM = ["paint", "glass", "tyre", "outside"]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sequence")
    ap.add_argument("--masks", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--parts", required=True)
    args = ap.parse_args()
    root, mroot = Path(args.sequence), Path(args.masks)
    out = mroot / "compare.json"
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    pc = yaml.safe_load(Path(args.parts).read_text(encoding="utf-8"))
    pc_box = copy.deepcopy(pc)
    pc_box["rules"]["tyre"].pop("wheel_r_margin_m", None)
    _ = load_profile((Path(args.config).resolve().parent / cfg["modes"]["profile"]).resolve())
    tol = float(cfg["modes"]["tolerance_deg"])
    cam = json.loads((root / "manifest.json").read_text())["camera"]
    W, H = cam["w"], cam["h"]
    f = (W / 2) / math.tan(math.radians(cam["fov_deg"] / 2))

    conf = {r: {s: 0 for s in SAM} for r in NAMES.values()}
    conf_box_tyre = {"rule_tyre": {s: 0 for s in SAM}, "rule_other": {s: 0 for s in SAM}}
    sam_vs_wheels = {"tp": 0, "fp": 0, "fn": 0}
    frames = 0
    for fpath in sorted((root / "frames").glob("*.npz")):
        name = fpath.stem
        mpaths = {c: mroot / c / f"{name}.png" for c in ("car", "car_glass", "car_tire", "car_paint")}
        if not all(p.exists() for p in mpaths.values()):
            continue
        frames += 1
        M = {c: np.array(Image.open(p)) > 0 for c, p in mpaths.items()}
        d = np.load(fpath)
        xyz = d["raw_xyz"].astype(np.float64)
        tags, matched = match_tags(xyz, d["sem"], tol)
        obj = matched_obj(xyz, d["sem"], tol)
        actors = json.loads((root / "actors" / f"{name}.json").read_text())
        part, _, _ = label_parts(xyz, tags, obj, actors, pc)
        part_box, _, _ = label_parts(xyz, tags, obj, actors, pc_box)
        lab = (part > 0) & matched & (xyz[:, 0] > 0.5)
        u = np.round(W / 2 + f * xyz[:, 1] / np.maximum(xyz[:, 0], 1e-6)).astype(int)
        v = np.round(H / 2 - f * xyz[:, 2] / np.maximum(xyz[:, 0], 1e-6)).astype(int)
        lab &= (u >= 0) & (u < W) & (v >= 0) & (v < H)
        for i in np.flatnonzero(lab):
            uu, vv = u[i], v[i]
            if M["car_glass"][vv, uu]:
                s = "glass"
            elif M["car_tire"][vv, uu]:
                s = "tyre"
            elif M["car_paint"][vv, uu] or M["car"][vv, uu]:
                s = "paint"
            else:
                s = "outside"
            conf[NAMES[int(part[i])]][s] += 1
            conf_box_tyre["rule_tyre" if part_box[i] == PART_TYRE else "rule_other"][s] += 1
            wheel = part[i] == PART_TYRE                  # v2 tyre = CARLA wheel cylinders
            if s == "tyre" and wheel:
                sam_vs_wheels["tp"] += 1
            elif s == "tyre":
                sam_vs_wheels["fp"] += 1
            elif wheel and s != "outside":
                sam_vs_wheels["fn"] += 1

    def agree(c):
        inside = {r: sum(v for s, v in row.items() if s != "outside") for r, row in c.items()}
        return {r: (c[r][r] / inside[r] if inside[r] else None) for r in c}

    t = sam_vs_wheels
    res = {"frames_with_masks": frames,
           "confusion_rule_v2_x_sam3": conf,
           "agreement_rule_v2_given_inside_car_mask": agree(conf),
           "box_tyre_rule_x_sam3": conf_box_tyre,
           "sam3_tyre_vs_carla_wheels": {**t, "precision": t["tp"] / max(t["tp"] + t["fp"], 1),
                                          "recall": t["tp"] / max(t["tp"] + t["fn"], 1)},
           "note": "SAM 3 script completed in 19 lines (see header); masks are a reference, not ground truth"}
    out.write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
