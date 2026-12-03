#!/usr/bin/env python3
"""Gates 1 and 2 of config/closed_loop_aeb_plan.md (gate 3, the oracle, is in aeb_eval.py's output).

Gate 1, determinism: the first instance is driven again into <root>/gates/det_<id>; every frame must be
identical to passes/<id> (xyz, intensity, tag, matched, target box).
Gate 2, equivalence: the first 10 instances, MATSENSE and UNIFORM at k 0.30, are run closed loop: SFA3D
and the AEB act online (sfa_worker.py, sam3 env) and the ego brakes in the simulator. The trigger frame
and the collision (box overlap seen in the simulator) must equal the offline result in eval_sfa3d.json.
Writes <root>/gates/gates.json (refuses to overwrite). Run with the PCLA env (carla); needs aeb_eval.py
to have run on those instances first.

    python aeb_closed_loop_check.py ../data/aeb_town03 --config ../config/phase1_kitti.yaml --sfa C:/Users/debor/Desktop/carla/SFA3D
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "phase1"))
from acquire_sequence import load_config  # noqa: E402
from aeb_drive import run_pass  # noqa: E402

SAM3 = r"C:\Users\debor\miniconda3\envs\sam3\python.exe"
N_EQUIV = 10
MODES_CHECK = ("MATSENSE", "UNIFORM")
K = 0.30


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root")
    ap.add_argument("--config", required=True)
    ap.add_argument("--sfa", required=True)
    args = ap.parse_args()
    root = Path(args.root)
    gdir = root / "gates"
    if (gdir / "gates.json").exists():
        raise SystemExit(f"{gdir / 'gates.json'} exists: refusing to overwrite")
    gdir.mkdir(exist_ok=True)
    sc = json.loads((root / "scenarios.json").read_text())
    sites = {s["site"]: s for s in sc["sites"]}
    cfg = load_config(Path(args.config))
    import carla
    client = carla.Client(cfg["carla"]["host"], cfg["carla"]["port"]); client.set_timeout(30.0)
    world = client.get_world()
    if world.get_map().name.split("/")[-1] != sc["town"]:
        raise SystemExit(f"STOP: open {sc['town']} in CARLA")
    insts = sc["instances"]
    report = {"gate1": None, "gate2": []}

    # gate 1
    i0 = insts[0]
    ref = root / "passes" / i0["id"]
    det = gdir / f"det_{i0['id']}"
    if det.exists():
        raise SystemExit(f"{det} exists: refusing to overwrite")
    run_pass(client, world, carla, i0, sites[i0["site"]], cfg, record_dir=det)
    a, b = sorted((ref / "frames").glob("*.npz")), sorted((det / "frames").glob("*.npz"))
    diffs = []
    if len(a) != len(b):
        diffs.append(f"frame count {len(a)} vs {len(b)}")
    for fa, fb in zip(a, b):
        A, B = np.load(fa), np.load(fb)
        for key in A.files:
            if not np.array_equal(A[key], B[key], equal_nan=A[key].dtype.kind == "f"):
                diffs.append(f"{fa.name}:{key}")
    report["gate1"] = {"instance": i0["id"], "frames": len(a), "identical": not diffs, "diffs": diffs[:20]}
    print(f"gate 1 ({i0['id']}): {'PASS' if not diffs else 'FAIL ' + str(diffs[:5])}", flush=True)

    # gate 2
    w = subprocess.Popen([SAM3, "-W", "ignore", str(HERE / "sfa_worker.py"), "--config", args.config,
                          "--sfa", args.sfa], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    assert json.loads(w.stdout.readline()).get("ready")
    tmp = Path(tempfile.mkdtemp(prefix="aeb_cl_"))
    for inst in insts[:N_EQUIV]:
        off = json.loads((root / "passes" / inst["id"] / "eval_sfa3d.json").read_text())["outcomes"]
        man = json.loads((root / "passes" / inst["id"] / "manifest.json").read_text())
        for mode in MODES_CHECK:
            def perceive(fr, mode=mode):
                p = tmp / "frame.npz"
                np.savez(p, **{k: v for k, v in fr.items() if k != "n"})
                w.stdin.write(json.dumps({"npz": str(p), "mode": mode, "k": K, "v": inst["v"],
                                          "front": man["ego_front"]}) + "\n"); w.stdin.flush()
                return json.loads(w.stdout.readline())["trigger"]
            r = run_pass(client, world, carla, inst, sites[inst["site"]], cfg, perceive=perceive)
            o = off[f"{mode}_k{K:.2f}"]
            ok = (r["trigger_frame"] == o["trigger_frame"]) and (r["sim_overlap"] == o["collision"])
            report["gate2"].append({"instance": inst["id"], "mode": mode, "closed_loop_trigger": r["trigger_frame"],
                                    "offline_trigger": o["trigger_frame"], "closed_loop_collision": r["sim_overlap"],
                                    "offline_collision": o["collision"], "match": ok})
            print(f"gate 2 {inst['id']} {mode}: trigger {r['trigger_frame']} vs {o['trigger_frame']}, "
                  f"collision {r['sim_overlap']} vs {o['collision']} -> {'ok' if ok else 'MISMATCH'}", flush=True)
    w.stdin.close(); w.wait()
    report["gate2_pass"] = all(x["match"] for x in report["gate2"])
    report["gate1_pass"] = report["gate1"]["identical"]
    (gdir / "gates.json").write_text(json.dumps(report, indent=1))
    print(f"gate 1 {'PASS' if report['gate1_pass'] else 'FAIL'}, gate 2 {'PASS' if report['gate2_pass'] else 'FAIL'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
