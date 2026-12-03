#!/usr/bin/env python3
"""Offline AEB evaluation of recorded passes (config/closed_loop_aeb_plan.md), perception SFA3D.

Per pass and frame: the modes (phase1/modes.py, profile and settings from the config, as make_modes.py),
SFA3D on each mode x k (input as phase2/sfa_detect.py: y negated, returns < 3 m dropped, intensity x k
clipped to 0..1, the LiDAR is at 1.73 m so no z shift), the AEB rule on its car detections, the trigger
frame, and the outcome (aeb_common.outcome). Also the oracle (the target's true box as the only
detection), which is gate 3. Writes <pass>/eval_sfa3d.json (refuses to overwrite).
Run with the sam3 env (torch, cv2):

    python aeb_eval.py ../data/aeb_town03 --config ../config/phase1_kitti.yaml --sfa C:/Users/debor/Desktop/carla/SFA3D
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (HERE, HERE.parent / "phase1", HERE.parent / "phase2"):
    sys.path.insert(0, str(p))
from aeb_common import outcome, triggers  # noqa: E402
from modes import MODES, ModeSettings, classes_for, load_profile, make_modes  # noqa: E402

KS = (0.30, 0.50)
MIN_RANGE = 3.0


def sfa_cars(detect, xyz, inten, k):
    ok = np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) >= MIN_RANGE)
    P = np.c_[xyz[ok, 0], -xyz[ok, 1], xyz[ok, 2], np.clip(inten[ok] * k, 0.0, 1.0)].astype(np.float32)
    return [{"x": d["x"], "y": -d["y"], "l": d["l"], "w": d["w"], "score": d["score"]}
            for d in detect(P) if d["cls"] == 1]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root", help="data/aeb_<town> (scenarios.json, passes/)")
    ap.add_argument("--config", required=True)
    ap.add_argument("--sfa", required=True)
    ap.add_argument("--passes", default="passes")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()
    import torch
    import yaml
    from sfa_detect import load_sfa

    root = Path(args.root)
    sc = json.loads((root / "scenarios.json").read_text())
    sites = {s["site"]: s for s in sc["sites"]}
    cfg_path = Path(args.config).resolve()
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    mc = cfg["modes"]
    profile = load_profile((cfg_path.parent / mc["profile"]).resolve())
    profile.check_condition(mc["condition"])
    st = ModeSettings(condition=mc["condition"], range_bin_m=float(mc["range_bin_m"]),
                      shuffle_seed=int(mc["shuffle_seed"]))
    detect = load_sfa(Path(args.sfa), torch.device("cuda" if torch.cuda.is_available() else "cpu"))

    passes = sorted(p for p in (root / args.passes).iterdir() if (p / "manifest.json").exists())
    for pi, pdir in enumerate(passes):
        if args.only and pdir.name not in args.only:
            continue
        outp = pdir / "eval_sfa3d.json"
        if outp.exists():
            print(f"[skip] {outp} exists"); continue
        t0 = time.time()
        man = json.loads((pdir / "manifest.json").read_text())
        inst = man["instance_def"]; site = sites[inst["site"]]
        v, front = inst["v"], man["ego_front"]
        frames = sorted((pdir / "frames").glob("*.npz"))
        keys = [f"{m}_k{k:.2f}" for m in MODES for k in KS]
        trig = {key: None for key in keys}; trig["ORACLE"] = None
        dets_log = {key: [] for key in keys}
        for f in frames:
            n = int(f.stem)
            d = np.load(f)
            xyz, inten = d["xyz"].astype(np.float64), d["intensity"].astype(np.float64)
            cls = classes_for(d["tag"].astype(np.int64), d["matched"], profile)
            ints, _ = make_modes(xyz, inten, cls, profile, st, with_optional=False)
            for m in MODES:
                for k in KS:
                    key = f"{m}_k{k:.2f}"
                    cars = sfa_cars(detect, xyz, ints[m].astype(np.float64), k)
                    dets_log[key].append([[round(c["x"], 2), round(c["y"], 2), round(c["l"], 2), round(c["score"], 3)]
                                          for c in cars])
                    if trig[key] is None and triggers(cars, v, front):
                        trig[key] = n
            tb = d["target_sensor"]
            if trig["ORACLE"] is None and np.isfinite(tb).all() and \
                    triggers([{"x": tb[0], "y": tb[1], "l": 2 * tb[4]}], v, front):
                trig["ORACLE"] = n
        res = {"instance": inst, "t_end": man["t_end"], "n_frames": len(frames), "ks": KS, "outcomes": {},
               "detections": dets_log, "tool": "evaluation_v2/phase3/aeb_eval.py",
               "created": time.strftime("%Y-%m-%d %H:%M:%S")}
        for key, tf in trig.items():
            res["outcomes"][key] = outcome(inst, site["path"], man["ego_bb"], man["tgt_bb"], tf, man["t_end"])
        outp.write_text(json.dumps(res))
        col = {k_: int(o["collision"]) for k_, o in res["outcomes"].items() if k_.endswith("k0.30") or k_ == "ORACLE"}
        print(f"[{pi + 1}/{len(passes)}] {inst['id']}: {len(frames)} frames, {time.time() - t0:.0f} s, "
              f"collision k0.30 {col}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
