#!/usr/bin/env python3
"""AEB perception worker for the closed-loop check (run with the sam3 env; the CARLA client runs in PCLA).

Reads one JSON request per line on stdin: {"npz": path, "mode": "MATSENSE", "k": 0.30, "v": m/s,
"front": m}; computes the modes from the frame exactly as aeb_eval.py, runs SFA3D and the AEB rule, and
writes one JSON line: {"trigger": bool, "n_cars": int}. Same code path as aeb_eval.py (sfa_cars, triggers).

    python sfa_worker.py --config ../config/phase1_kitti.yaml --sfa C:/Users/debor/Desktop/carla/SFA3D
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (HERE, HERE.parent / "phase1", HERE.parent / "phase2"):
    sys.path.insert(0, str(p))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--sfa", required=True)
    args = ap.parse_args()
    out = sys.stdout
    sys.stdout = sys.stderr          # SFA3D prints while loading: keep stdout for the protocol only
    import torch
    import yaml
    from aeb_common import triggers
    from aeb_eval import sfa_cars
    from modes import ModeSettings, classes_for, load_profile, make_modes
    from sfa_detect import load_sfa
    cfg_path = Path(args.config).resolve()
    mc = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))["modes"]
    profile = load_profile((cfg_path.parent / mc["profile"]).resolve())
    st = ModeSettings(condition=mc["condition"], range_bin_m=float(mc["range_bin_m"]),
                      shuffle_seed=int(mc["shuffle_seed"]))
    detect = load_sfa(Path(args.sfa), torch.device("cuda" if torch.cuda.is_available() else "cpu"))
    out.write(json.dumps({"ready": True}) + "\n"); out.flush()
    for line in sys.stdin:
        if not line.strip():
            continue
        r = json.loads(line)
        d = np.load(r["npz"])
        xyz, inten = d["xyz"].astype(np.float64), d["intensity"].astype(np.float64)
        cls = classes_for(d["tag"].astype(np.int64), d["matched"], profile)
        ints, _ = make_modes(xyz, inten, cls, profile, st, with_optional=False)
        cars = sfa_cars(detect, xyz, ints[r["mode"]].astype(np.float64), float(r["k"]))
        out.write(json.dumps({"trigger": bool(triggers(cars, r["v"], r["front"])), "n_cars": len(cars)}) + "\n")
        out.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
