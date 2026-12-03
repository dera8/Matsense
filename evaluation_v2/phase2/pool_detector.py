#!/usr/bin/env python3
"""Across-sequence analysis of the detector replication (config/detector_plan.md).

Reads every <data>/paired_*kitti*/sfa_k<K>/compare.json, takes the per-sequence mean per-frame difference
in detected vehicles for the primary contrasts, and tests them across sequences (sign count, exact
Wilcoxon signed-rank). The first sequence (paired_kitti_001) is listed but excluded from the test.
Writes <data>/detector_pooled.md (overwrites only its own previous output).

    python pool_detector.py ../data
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

CONTRASTS = [("MATSENSE", "UNIFORM"), ("MATSENSE", "SHUFFLED"), ("SHUFFLED", "UNIFORM"), ("UNIFORM", "RAW")]
EXCLUDED = {"paired_kitti_001"}


def main() -> int:
    data = Path(sys.argv[1])
    lines = ["# SFA3D detector across sequences", "",
             "Outcome: recorded vehicles detected per frame; entries are per-sequence mean differences "
             "(per-frame Wilcoxon p, frames differing). Frames are consecutive, so per-sequence p is optimistic.", ""]
    for k in ("0.30", "0.50"):
        rows = []
        for p in sorted(data.glob(f"paired_*kitti*/sfa_k{k}/compare.json")):
            name = p.parts[-3]
            c = json.loads(p.read_text())
            t = {(x["a"], x["b"]): x["n_actors_detected"] for x in c["tests"]}
            s = c["summary"]
            nf = len(json.loads((p.parent / "MATSENSE.json").read_text())["frames"])
            rows.append((name, nf, s, t))
        lines += [f"## k = {k} ({'primary' if k == '0.30' else 'sensitivity'})", "",
                  "| sequence | frames | actors in window | detected MATSENSE / UNIFORM / SHUFFLED / RAW | "
                  + " | ".join(f"{a} - {b}" for a, b in CONTRASTS) + " |",
                  "|---|---:|---:|---|" + "---|" * len(CONTRASTS)]
        for name, nf, s, t in rows:
            det = " / ".join(f"{s[m]['n_actors_detected']:.2f}" for m in ("MATSENSE", "UNIFORM", "SHUFFLED", "RAW"))
            cells = []
            for ab in CONTRASTS:
                x = t.get(ab)
                cells.append(f"{x['mean_diff']:+.3f} ({x['p']:.2g}, {x['frames_differ']})" if x else "-")
            tag = " (excluded)" if name in EXCLUDED else ""
            lines.append(f"| {name}{tag} | {nf} | {s['MATSENSE']['n_actors_in_window']:.2f} | {det} | "
                         + " | ".join(cells) + " |")
        lines += ["", "Across sequences (excluded ones left out):", ""]
        for ab in CONTRASTS:
            d = np.array([t[ab]["mean_diff"] for name, _, _, t in rows if name not in EXCLUDED and ab in t])
            if len(d) == 0:
                continue
            pos, neg = int(np.sum(d > 0)), int(np.sum(d < 0))
            p = float(wilcoxon(d, method="exact").pvalue) if np.any(d != 0) and len(d) >= 2 else float("nan")
            lines.append(f"- {ab[0]} - {ab[1]}: n = {len(d)}, mean {d.mean():+.3f}, median {np.median(d):+.3f}, "
                         f"positive {pos}, negative {neg}, exact Wilcoxon p = {p:.3g}")
        lines.append("")
    out = data / "detector_pooled.md"
    out.write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
