#!/usr/bin/env python3
"""Analysis of the AEB study (config/closed_loop_aeb_plan.md, with its amendments), perception SFA3D.

Unit: the site. Per site and contrast: collisions(MATSENSE) - collisions(control) over its S1-S3 instances
that were run. Across sites: sign count and exact Wilcoxon signed-rank (two-sided; sites with a zero
difference are dropped, Wilcoxon's original zero handling, and their number is reported). Holm over the
primary tests run so far (MATSENSE - UNIFORM and MATSENSE - SHUFFLED at k 0.30; the Autoware perception
adds two more when it runs, and the correction is then redone over 4). Also: discordant instances (both
directions, listed), phantom brakes (S0), impact speed, UNIFORM - RAW, k 0.50, oracle, run-to-run noise.
Writes <data>/aeb_results.md and aeb_results.json (overwrites only its own previous output).

    python pool_aeb.py ../data aeb_town03_r2 aeb_town10hd_r2
"""
from __future__ import annotations

import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

MODES = ("RAW", "UNIFORM", "MATSENSE", "SHUFFLED")
PRIMARY = [("MATSENSE", "UNIFORM"), ("MATSENSE", "SHUFFLED")]
SECONDARY = [("UNIFORM", "RAW"), ("SHUFFLED", "UNIFORM")]
KS = ("0.30", "0.50")


def holm(ps):
    order = np.argsort(ps); m = len(ps); adj = np.empty(m); run = 0.0
    for r, i in enumerate(order):
        run = max(run, min(1.0, (m - r) * ps[i])); adj[i] = run
    return adj


def main() -> int:
    data = Path(sys.argv[1]); roots = sys.argv[2:]
    E, noise, not_run = [], [], []
    for r in roots:
        for f in sorted((data / r / "passes").glob("*/eval_sfa3d.json")):
            E.append(json.loads(f.read_text()))
        for f in sorted((data / r / "passes").glob("*/failed.json")):
            not_run.append(json.loads(f.read_text()))
        nf = data / r / "noise" / "noise.json"
        noise.append((r, json.loads(nf.read_text())["summary"] if nf.exists() else None))
    thr = [e for e in E if e["instance"]["scenario"] != "S0"]
    s0 = [e for e in E if e["instance"]["scenario"] == "S0"]
    sites = sorted({e["instance"]["site"] for e in E})
    col = lambda e, m, k: int(e["outcomes"][f"{m}_k{k}"]["collision"])  # noqa: E731

    L = ["# AEB study, perception SFA3D", "",
         f"Maps: {', '.join(roots)}. Sites: {len(sites)}. Instances evaluated: {len(E)} "
         f"({len(thr)} with a target, {len(s0)} empty-lane). Not run: {len(not_run)}.", "",
         f"Oracle (gate 3): {sum(int(e['outcomes']['ORACLE']['collision']) for e in thr)} collisions "
         f"over {len(thr)} instances.", ""]
    for r, s in noise:
        L.append(f"Run-to-run noise {r}: " + (f"{s['frames_differ']}/{s['frames']} frames differ, "
                 f"{s['trigger_changed']} trigger and {s['collision_changed']} collision outcomes changed "
                 f"out of {s['outcome_keys']}" if s else "not measured yet"))
    L.append("")
    res = {"tests": []}
    for k in KS:
        L += [f"## k = {k} ({'primary' if k == '0.30' else 'sensitivity'})", "",
              "| mode | collisions | of | mean impact speed (m/s) among collisions | phantom brakes (S0) |",
              "|---|---:|---:|---:|---:|"]
        for m in MODES:
            c = [e for e in thr if col(e, m, k)]
            vi = np.mean([e["outcomes"][f"{m}_k{k}"]["impact_speed"] for e in c]) if c else 0.0
            ph = sum(e["outcomes"][f"{m}_k{k}"]["trigger_frame"] is not None for e in s0)
            L.append(f"| {m} | {len(c)} | {len(thr)} | {vi:.2f} | {ph} / {len(s0)} |")
        L += ["", "| contrast (a - b) | sites + / - / 0 | mean per-site diff | exact Wilcoxon p | a collides, b not | b collides, a not |",
              "|---|---|---:|---:|---:|---:|"]
        for a, b in PRIMARY + SECONDARY:
            per = defaultdict(int)
            for e in thr:
                per[e["instance"]["site"]] += col(e, a, k) - col(e, b, k)
            d = np.array([per[s] for s in sites], float)
            nz = d[d != 0]
            p = float(wilcoxon(nz, method="exact").pvalue) if len(nz) >= 1 else 1.0
            ab = [e["instance"]["id"] for e in thr if col(e, a, k) and not col(e, b, k)]
            ba = [e["instance"]["id"] for e in thr if col(e, b, k) and not col(e, a, k)]
            t = {"k": k, "a": a, "b": b, "per_site": dict(zip(sites, d.tolist())), "p": p,
                 "pos": int((d > 0).sum()), "neg": int((d < 0).sum()), "zero": int((d == 0).sum()),
                 "a_not_b": ab, "b_not_a": ba, "primary": k == "0.30" and (a, b) in PRIMARY}
            res["tests"].append(t)
            L.append(f"| {a} - {b} | {t['pos']} / {t['neg']} / {t['zero']} | {d.mean():+.2f} | {p:.3g} | "
                     f"{len(ab)} | {len(ba)} |")
        L.append("")
    prim = [t for t in res["tests"] if t["primary"]]
    adj = holm(np.array([t["p"] for t in prim]))
    L += ["## Primary tests, Holm-adjusted (over the tests run so far)", ""]
    for t, pa in zip(prim, adj):
        t["p_holm"] = float(pa)
        L.append(f"- {t['a']} - {t['b']}, k 0.30: p = {t['p']:.3g}, Holm p = {pa:.3g}")
    L += ["", "## Discordant instances at k 0.30 (primary contrasts)", ""]
    for t in prim:
        L.append(f"- {t['a']} collides, {t['b']} does not: {', '.join(t['a_not_b']) or 'none'}")
        L.append(f"- {t['b']} collides, {t['a']} does not: {', '.join(t['b_not_a']) or 'none'}")
    if not_run:
        L += ["", "Not run: " + ", ".join(x["instance"] for x in not_run)]
    (data / "aeb_results.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (data / "aeb_results.json").write_text(json.dumps(res, indent=1))
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
