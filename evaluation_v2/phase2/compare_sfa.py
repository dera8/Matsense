#!/usr/bin/env python3
"""Paired comparison of SFA3D detections between modes (output of sfa_detect.py).

Per frame and mode: car detections, detections on vehicle returns, off-vehicle detections, and the
recorded vehicles detected (a car detection centre within --match-m of the actor's box centre, among
actors inside SFA3D's windows, |x| < 50 m and |y| < 25 m). Per actor and frame: the best score of a
matching detection (0 if none), compared between modes on the same actor-frame pairs.
Pairs are tested with the Wilcoxon signed-rank test on per-frame values (zero differences dropped).
Writes <dataset>/sfa/compare.json and compare.md (refuses to overwrite).

    python compare_sfa.py ../data/parts_kitti_001 --sequence ../data/seq_town03_kitti_001
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

PAIRS = [("MATSENSE_PARTS", "MATSENSE"), ("MATSENSE_PARTS", "PARTS_SHUFFLED"), ("MATSENSE_PARTS", "UNIFORM"),
         ("MATSENSE", "RAW"), ("UNIFORM", "RAW"), ("MATSENSE_PARTS", "RAW"),
         ("MATSENSE", "UNIFORM"), ("MATSENSE", "SHUFFLED"), ("MATSENSE", "SHUFFLED_LEVEL"),
         ("SHUFFLED", "UNIFORM")]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--sequence", required=True)
    ap.add_argument("--match-m", type=float, default=2.0)
    ap.add_argument("--sfa-dir", default="sfa")
    args = ap.parse_args()
    sd = Path(args.dataset) / args.sfa_dir
    if (sd / "compare.json").exists():
        raise SystemExit(f"{sd / 'compare.json'} exists: refusing to overwrite")
    runs = {p.stem: json.loads(p.read_text()) for p in sd.glob("*.json") if p.stem != "compare"}
    seq = Path(args.sequence)

    per = {}
    for mode, r in runs.items():
        rows = []
        for fr in r["frames"]:
            cars = [d for d in fr["detections"] if d["cls"] == 1]
            actors = json.loads((seq / "actors" / f"{fr['frame']}.json").read_text())
            best = {}
            for a in actors:
                ax, ay = a["bbox_centre_sensor"][0], a["bbox_centre_sensor"][1]
                if not (abs(ax) < 50 and abs(ay) < 25):
                    continue
                s = [d["score"] for d in cars if math.hypot(d["x"] - ax, d["y"] - ay) <= args.match_m]
                best[a["id"]] = max(s) if s else 0.0
            rows.append({"frame": fr["frame"], "n_car": len(cars),
                         "n_on": sum(d["on_vehicle"] for d in cars),
                         "n_off": sum(not d["on_vehicle"] for d in cars),
                         "n_actors_in_window": len(best),
                         "n_actors_detected": sum(v > 0 for v in best.values()),
                         "best_score": best})
        per[mode] = rows

    summary = {}
    for mode, rows in per.items():
        summary[mode] = {k: float(np.mean([r[k] for r in rows]))
                         for k in ("n_car", "n_on", "n_off", "n_actors_in_window", "n_actors_detected")}
        sc = [v for r in rows for v in r["best_score"].values() if v > 0]
        summary[mode]["mean_score_detected"] = float(np.mean(sc)) if sc else None
        tot = sum(r["n_actors_in_window"] for r in rows)
        summary[mode]["recall_actors"] = sum(r["n_actors_detected"] for r in rows) / tot if tot else None

    tests = []
    for a, b in PAIRS:
        if a not in per or b not in per:
            continue
        ra, rb = per[a], per[b]
        t = {"a": a, "b": b}
        for k in ("n_car", "n_on", "n_off", "n_actors_detected"):
            x = np.array([r[k] for r in ra], float); y = np.array([r[k] for r in rb], float)
            d = x - y
            t[k] = {"mean_diff": float(d.mean()), "frames_differ": int(np.sum(d != 0)),
                    "p": float(wilcoxon(x, y).pvalue) if np.any(d != 0) else 1.0}
        xs, ys = [], []
        for fa, fb in zip(ra, rb):
            for aid, v in fa["best_score"].items():
                if aid in fb["best_score"]:
                    xs.append(v); ys.append(fb["best_score"][aid])
        xs, ys = np.array(xs), np.array(ys)
        dd = xs - ys
        t["best_score"] = {"pairs": int(len(xs)), "mean_diff": float(dd.mean()) if len(dd) else 0.0,
                           "median_abs_diff": float(np.median(np.abs(dd))) if len(dd) else 0.0,
                           "p": float(wilcoxon(xs, ys).pvalue) if np.any(dd != 0) else 1.0}
        tests.append(t)

    res = {"match_m": args.match_m, "summary": summary, "tests": tests}
    (sd / "compare.json").write_text(json.dumps(res, indent=1))
    lines = ["# SFA3D, paired comparison between modes", "",
             "| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |",
             "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for m, s in summary.items():
        lines.append(f"| {m} | {s['n_car']:.2f} | {s['n_on']:.2f} | {s['n_off']:.2f} | {s['n_actors_in_window']:.2f} | "
                     f"{s['n_actors_detected']:.2f} | {s['recall_actors'] or 0:.3f} | {s['mean_score_detected'] or 0:.3f} |")
    lines += ["", "| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |",
              "|---|---|---|---|---|"]
    for t in tests:
        lines.append(f"| {t['a']} vs {t['b']} | {t['n_car']['mean_diff']:+.3f} ({t['n_car']['p']:.3g}) | "
                     f"{t['n_on']['mean_diff']:+.3f} ({t['n_on']['p']:.3g}) | "
                     f"{t['n_actors_detected']['mean_diff']:+.3f} ({t['n_actors_detected']['p']:.3g}, "
                     f"{t['n_actors_detected']['frames_differ']}) | {t['best_score']['mean_diff']:+.4f} "
                     f"({t['best_score']['p']:.3g}, {t['best_score']['pairs']}) |")
    (sd / "compare.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
