#!/usr/bin/env python3
"""Vargha-Delaney A12 on the Frechet distances (E3, E4, E5, E7), per cell, with a percentile bootstrap
over blocks (paired resampling: a block is drawn with all its arms; 10 000 resamples, seed 7).

    python replication/a12.py [--results replication/results] --out <dir>

Reads the pairs.csv of each campaign and writes <dir>/a12_lav.csv (E3 main campaign, E7 camera removed,
E4 ablation; the file stored as results/E3_closed_loop_LAV/a12.csv) and <dir>/a12_tfpp.csv (E5; stored as
results/E5_second_agent_TFPP/a12.csv). The computation is the one of the script that produced the stored
files, with the input paths made arguments.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd


def a12(x, y):
    x, y = np.asarray(x), np.asarray(y)
    gt = (x[:, None] > y[None, :]).sum()
    eq = (x[:, None] == y[None, :]).sum()
    return (gt + 0.5 * eq) / (len(x) * len(y))


def mag(a):
    d = abs(a - 0.5)
    return "negligible" if d < 0.06 else "small" if d < 0.14 else "medium" if d < 0.21 else "large"


def run(pairs_csv, comps, label, B=10000, seed=7):
    p = pd.read_csv(pairs_csv, dtype={"scenario_id": str})
    w = p.pivot_table(index=["scenario_id", "condition", "block"], columns="arm", values="frechet")
    rng = np.random.default_rng(seed)
    rows = []
    for (sc, cond), g in w.groupby(level=[0, 1]):
        for a, b in comps:
            if a not in g or b not in g:
                continue
            d = g[[a, b]].dropna()
            x, y = d[a].to_numpy(), d[b].to_numpy()
            n = len(d)
            boot = []
            for _ in range(B):
                i = rng.integers(0, n, n)
                boot.append(a12(x[i], y[i]))
            lo, hi = np.percentile(boot, [2.5, 97.5])
            v = a12(x, y)
            rows.append(dict(campaign=label, scenario_id=sc, condition=cond, a=a, b=b, n=n,
                             A12=round(v, 3), ci_lo=round(lo, 3), ci_hi=round(hi, 3), magnitude=mag(v),
                             paired_frac_a_gt_b=round(float((x > y).mean()), 2)))
    return pd.DataFrame(rows)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", type=Path, default=Path(__file__).resolve().parent / "results")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    R = a.results
    prim = [("matsense", "uniform"), ("matsense", "shuffled")]
    chk = [(x, "noise") for x in ("matsense", "uniform", "shuffled")]
    lav = pd.concat([
        run(R / "E3_closed_loop_LAV/pairs.csv", prim + chk, "main"),
        run(R / "E7_camera_removed/pairs.csv", prim + chk, "camera_zero"),
        run(R / "E4_ablation/pairs.csv",
            [("intensity_only", "noise"), ("geometry_only", "noise"), ("matsense", "noise"),
             ("intensity_only", "matsense"), ("geometry_only", "matsense")], "ablation")])
    lav.to_csv(a.out / "a12_lav.csv", index=False)
    run(R / "E5_second_agent_TFPP/pairs.csv", prim + chk, "tfpp").to_csv(a.out / "a12_tfpp.csv", index=False)
    print(f"wrote {a.out / 'a12_lav.csv'} and {a.out / 'a12_tfpp.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
