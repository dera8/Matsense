#!/usr/bin/env python3
"""Run-to-run sensor noise of the drive-through passes (amendment 7 of config/closed_loop_aeb_plan.md).

  drive    (PCLA env, map open): 10 instances, every round(n/10)-th in run order from the first, are
           driven again into <root>/noise/<id> (same layout as passes/).
  compare  (after `aeb_eval.py <root> --passes noise`): per instance, frames that differ from passes/<id>,
           and per mode x k (and the oracle) whether the trigger frame or the collision changed.
           Writes <root>/noise/noise.json (refuses to overwrite).

    python aeb_noise_check.py drive ../data/aeb_town10hd_r2 --config ../config/phase1_kitti.yaml
    python aeb_noise_check.py compare ../data/aeb_town10hd_r2
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "phase1"))


def chosen(sc: dict) -> list[dict]:
    insts = sc["instances"]
    step = max(1, round(len(insts) / 10))
    return insts[::step][:10]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("drive", "compare"))
    ap.add_argument("root")
    ap.add_argument("--config")
    args = ap.parse_args()
    root = Path(args.root)
    sc = json.loads((root / "scenarios.json").read_text())
    pick = chosen(sc)
    nd = root / "noise"

    if args.what == "drive":
        from acquire_sequence import load_config, sha256_file
        from aeb_drive import run_pass
        import carla
        cfg = load_config(Path(args.config))
        client = carla.Client(cfg["carla"]["host"], cfg["carla"]["port"]); client.set_timeout(30.0)
        world = client.get_world()
        if world.get_map().name.split("/")[-1] != sc["town"]:
            raise SystemExit(f"STOP: open {sc['town']} in CARLA")
        sites = {s["site"]: s for s in sc["sites"]}
        for inst in pick:
            d = nd / inst["id"]
            if d.exists():
                print(f"[skip] {d} exists"); continue
            if not (root / "passes" / inst["id"] / "manifest.json").exists():
                print(f"[skip] {inst['id']}: no original pass"); continue
            res = run_pass(client, world, carla, inst, sites[inst["site"]], cfg, record_dir=d)
            res.update(instance_def=inst, tool="evaluation_v2/phase3/aeb_noise_check.py",
                       tool_sha256=sha256_file(Path(__file__)), created=time.strftime("%Y-%m-%d %H:%M:%S"))
            (d / "manifest.json").write_text(json.dumps(res, indent=1, default=str))
            print(f"  {inst['id']}: {res['n_frames']} frames", flush=True)
        return 0

    out = nd / "noise.json"
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    rows = []
    for inst in pick:
        a, b = root / "passes" / inst["id"], nd / inst["id"]
        if not (b / "eval_sfa3d.json").exists() or not (a / "eval_sfa3d.json").exists():
            rows.append({"instance": inst["id"], "missing": True}); continue
        fa, fb = sorted((a / "frames").glob("*.npz")), sorted((b / "frames").glob("*.npz"))
        diff = [x.name for x, y in zip(fa, fb)
                if not (np.load(x)["xyz"].shape == np.load(y)["xyz"].shape
                        and np.array_equal(np.load(x)["xyz"], np.load(y)["xyz"])
                        and np.array_equal(np.load(x)["intensity"], np.load(y)["intensity"]))]
        oa = json.loads((a / "eval_sfa3d.json").read_text())["outcomes"]
        ob = json.loads((b / "eval_sfa3d.json").read_text())["outcomes"]
        ch = {k: {"trigger": [oa[k]["trigger_frame"], ob[k]["trigger_frame"]],
                  "collision": [oa[k]["collision"], ob[k]["collision"]]}
              for k in oa if oa[k]["trigger_frame"] != ob[k]["trigger_frame"] or oa[k]["collision"] != ob[k]["collision"]}
        rows.append({"instance": inst["id"], "frames": len(fa), "frames_differ": diff, "outcomes_changed": ch,
                     "n_keys": len(oa)})
        print(f"  {inst['id']}: frames differ {len(diff)}/{len(fa)}, outcomes changed {len(ch)}/{len(oa)} "
              f"{list(ch)}", flush=True)
    ok = [r for r in rows if not r.get("missing")]
    summ = {"instances": len(ok), "frames": sum(r["frames"] for r in ok),
            "frames_differ": sum(len(r["frames_differ"]) for r in ok),
            "outcome_keys": sum(r["n_keys"] for r in ok),
            "trigger_changed": sum(sum(v["trigger"][0] != v["trigger"][1] for v in r["outcomes_changed"].values()) for r in ok),
            "collision_changed": sum(sum(v["collision"][0] != v["collision"][1] for v in r["outcomes_changed"].values()) for r in ok)}
    out.write_text(json.dumps({"summary": summ, "rows": rows}, indent=1))
    print("summary", summ)
    return 0


if __name__ == "__main__":
    sys.exit(main())
