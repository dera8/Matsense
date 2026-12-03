#!/usr/bin/env python3
"""Check B on the reconstructed street (config/twin_check_plan.md): gates, then measures and tests.

    python twin_analyze.py gates   ../data/twin_check     G1 tags, G2 alignment (first 3 test bags), G3 determinism
    python twin_analyze.py analyze ../data/twin_check     only if gates.json says PASS

<root>/real (twin_extract.py), <root>/sim and <root>/sim_repeat (twin_simulate.py). Writes <root>/gates.json,
<root>/results.md and results.json; refuses to overwrite gates.json.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr, wilcoxon

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "phase1"))
from modes import ModeSettings, classes_for, load_profile, make_modes  # noqa: E402

PROFILE = HERE.parents[1] / "campaign" / "config" / "profile_realbag_empirical_v4.json"
MODES = ("RAW", "UNIFORM", "MATSENSE", "SHUFFLED")
G1_MIN, G2_MATCH_MIN, G2_DR_MAX = 0.70, 0.40, 0.10
BAND = (20.0, 60.0)
LONG = {"2025-11-06-13-52-54", "2025-11-06-14-01-09", "2025-11-06-14-08-12_fixed", "2025-11-06-15-08-16",
        "2025-11-07-11-48-31", "2025-11-07-17-02-37_fixed", "2026-02-16-23-26-40", "2026-03-03-16-22-10",
        "2026-03-03-16-28-08"}   # amendment 3: bags covering at least 200 m


def holm(ps):
    order = np.argsort(ps); m = len(ps); adj = np.empty(m); run = 0.0
    for r, i in enumerate(order):
        run = max(run, min(1.0, (m - r) * ps[i])); adj[i] = run
    return adj


def load(root, stem, sub="sim"):
    s = np.load(root / sub / f"{stem}.npz")
    return s, json.loads(str(s["meta"]))


def gates(root: Path) -> int:
    out = root / "gates.json"
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    mapped = {int(k) for k in json.loads(PROFILE.read_text())["semantic_to_material"]}
    stems = sorted(p.stem for p in (root / "sim").glob("*.npz"))[:3]
    n_band = n_cal = n_real = n_match = 0
    drs = []
    for st in stems:
        s, meta = load(root, st)
        for sc in meta["scans"]:
            n_band += sc["n_sim_band"]
            n_cal += sum(c for t, c in sc["sim_band_tags"].items() if int(t) in mapped)
            n_real += sc["n_real"]; n_match += sc["n_matched"]
        drs.append(np.abs(s["dr"]))
    g1 = n_cal / max(n_band, 1)
    g2_rate = n_match / max(n_real, 1)
    g2_dr = float(np.median(np.concatenate(drs))) if drs else float("nan")
    rep = sorted(p.stem for p in (root / "sim_repeat").glob("*.npz"))
    g3 = None
    if rep:
        a, ma = load(root, rep[0]); b, mb = load(root, rep[0], "sim_repeat")
        sel = a["scan"] < len(mb["scans"])
        g3 = {"bag": rep[0], "scans": len(mb["scans"]),
              "identical": bool(np.array_equal(a["real_index"][sel], b["real_index"])
                                and np.array_equal(a["sim_intensity"][sel], b["sim_intensity"])
                                and np.array_equal(a["sim_tag"][sel], b["sim_tag"])),
              "matched_first": int(sel.sum()), "matched_repeat": int(len(b["real_index"]))}
    res = {"bags": stems,
           "G1": {"calibrated_frac": g1, "min": G1_MIN, "pass": g1 >= G1_MIN},
           "G2": {"match_rate": g2_rate, "median_abs_dr_m": g2_dr, "min_rate": G2_MATCH_MIN, "max_dr": G2_DR_MAX,
                  "pass": g2_rate >= G2_MATCH_MIN and g2_dr <= G2_DR_MAX},
           "G3": g3}
    res["pass"] = res["G1"]["pass"] and res["G2"]["pass"]
    out.write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    return 0


def analyze(root: Path) -> int:
    g = json.loads((root / "gates.json").read_text())
    if not g["pass"]:
        raise SystemExit("STOP: gates did not pass (gates.json)")
    prof = load_profile(PROFILE)
    pj = json.loads(PROFILE.read_text())
    settings = ModeSettings(condition="nominal", range_bin_m=5.0, shuffle_seed=0)
    stems = sorted(p.stem for p in (root / "sim").glob("*.npz"))
    rows, cls_vals = [], {}
    for st in stems:
        s, meta = load(root, st)
        real = np.load(root / "real" / f"{st}.npz")
        ri = real["intensity"][s["real_index"]].astype(np.float64)
        cls = classes_for(s["sim_tag"], s["sim_matched"], prof)
        keep = cls >= 0
        ri, cls_k, rng, scan = ri[keep], cls[keep], s["sim_range"][keep].astype(np.float64), s["scan"][keep]
        si = s["sim_intensity"][keep].astype(np.float64)
        M = {mo: np.empty_like(si) for mo in MODES}
        for k in np.unique(scan):
            sel = scan == k
            xyz = np.c_[rng[sel], np.zeros(sel.sum()), np.zeros(sel.sum())]
            out, _ = make_modes(xyz, si[sel], cls_k[sel], prof, settings, with_optional=False)
            for mo in MODES:
                M[mo][sel] = out[mo]
        band = (rng >= BAND[0]) & (rng <= BAND[1])
        r = {"bag": st, "n": int(keep.sum()), "n_band": int(band.sum()),
             "day": st[:10] if st.startswith("2025") else "2026"}
        pos = ri > 0
        for mo in MODES:
            r[f"rho_{mo}"] = float(spearmanr(ri, M[mo]).correlation)
            r[f"rho_band_{mo}"] = float(spearmanr(ri[band], M[mo][band]).correlation) if band.sum() > 10 else None
            ok = pos & (M[mo] > 0)
            lr = np.log(ri[ok]) - np.log(M[mo][ok])
            r[f"logerr_{mo}"] = float(np.median(np.abs(lr - np.median(lr))))
        r["n_real_zero"] = int((~pos).sum())
        rows.append(r)
        for c in np.unique(cls_k):
            cls_vals.setdefault(int(c), []).append(float(np.median(ri[band & (cls_k == c)])) if (band & (cls_k == c)).sum() >= 50 else np.nan)
        print(f"{st}: n {r['n']}, rho RAW {r['rho_RAW']:.3f} MATSENSE {r['rho_MATSENSE']:.3f} "
              f"SHUFFLED {r['rho_SHUFFLED']:.3f}", flush=True)

    L = ["# Check B on Guerickestraße: real VLP-32 vs simulated intensity", "",
         f"Test bags: {len(rows)} (presumed calibration bags excluded, see the plan). "
         f"Gates: G1 {g['G1']['calibrated_frac']:.2f}, G2 match {g['G2']['match_rate']:.2f}, "
         f"median |dr| {g['G2']['median_abs_dr_m']:.3f} m, G3 {g['G3']}", "",
         "UNIFORM is RAW times one number per scan: on these scale-free measures it equals RAW by construction.", "",
         "| mode | mean Spearman (3-60 m) | mean Spearman (20-60 m) | mean log error after one scale |",
         "|---|---:|---:|---:|"]
    for mo in MODES:
        L.append(f"| {mo} | {np.mean([r[f'rho_{mo}'] for r in rows]):.3f} | "
                 f"{np.nanmean([r[f'rho_band_{mo}'] if r[f'rho_band_{mo}'] is not None else np.nan for r in rows]):.3f} | "
                 f"{np.mean([r[f'logerr_{mo}'] for r in rows]):.3f} |")
    tests = []
    L += ["", "| contrast, per bag | measure | bags + / - / 0 | mean diff | exact Wilcoxon p |", "|---|---|---|---:|---:|"]
    for meas in ("rho", "rho_band", "logerr"):
        for a, b in (("MATSENSE", "RAW"), ("MATSENSE", "SHUFFLED")):
            d = np.array([(r[f"{meas}_{a}"] or np.nan) - (r[f"{meas}_{b}"] or np.nan) for r in rows], float)
            d = d[np.isfinite(d)]
            nz = d[d != 0]
            p = float(wilcoxon(nz, method="exact" if len(nz) <= 50 else "approx").pvalue) if len(nz) else 1.0
            t = {"measure": meas, "a": a, "b": b, "p": p, "pos": int((d > 0).sum()), "neg": int((d < 0).sum()),
                 "zero": int((d == 0).sum()), "mean": float(d.mean()) if len(d) else None,
                 "primary": meas == "rho"}
            tests.append(t)
            L.append(f"| {a} - {b} | {meas} | {t['pos']} / {t['neg']} / {t['zero']} | {t['mean']:+.4f} | {p:.3g} |")
    sub = [r for r in rows if r["bag"] in LONG]
    L += ["", f"Robustness (amendment 3), the {len(sub)} bags covering at least 200 m:", "",
          "| contrast, per bag | measure | bags + / - / 0 | mean diff | exact Wilcoxon p |", "|---|---|---|---:|---:|"]
    for meas in ("rho", "rho_band"):
        for a, b in (("MATSENSE", "RAW"), ("MATSENSE", "SHUFFLED")):
            d = np.array([(r[f"{meas}_{a}"] or np.nan) - (r[f"{meas}_{b}"] or np.nan) for r in sub], float)
            d = d[np.isfinite(d)]; nz = d[d != 0]
            p = float(wilcoxon(nz, method="exact").pvalue) if len(nz) else 1.0
            tests.append({"measure": meas, "a": a, "b": b, "p": p, "subset": "long", "primary": False,
                          "pos": int((d > 0).sum()), "neg": int((d < 0).sum()), "mean": float(d.mean()) if len(d) else None})
            L.append(f"| {a} - {b} | {meas} | {int((d > 0).sum())} / {int((d < 0).sum())} / {int((d == 0).sum())} | "
                     f"{d.mean() if len(d) else float('nan'):+.4f} | {p:.3g} |")
    prim = [t for t in tests if t["primary"]]
    for t, pa in zip(prim, holm(np.array([t["p"] for t in prim]))):
        t["p_holm"] = float(pa)
    L += ["", "Primary (Spearman 3-60 m), Holm over 2: " +
          "; ".join(f"{t['a']} - {t['b']} p = {t['p']:.3g}, Holm {t['p_holm']:.3g}" for t in prim), ""]
    # per class: median real intensity relative to asphalt, 20-60 m, median over bags, vs beta ratios
    names = list(prof.classes())
    med = {names[c]: float(np.nanmedian(v)) for c, v in cls_vals.items() if np.isfinite(v).any()}
    nb = {names[c]: int(np.isfinite(v).sum()) for c, v in cls_vals.items()}
    a0 = med.get("asphalt")
    L += ["| class | median real intensity (20-60 m, median over bags) | relative to asphalt | MatSense beta relative to asphalt | bags |",
          "|---|---:|---:|---:|---:|"]
    for c, v in sorted(med.items()):
        L.append(f"| {c} | {v:.1f} | {v / a0 if a0 else float('nan'):.3f} | "
                 f"{prof.beta[c] / prof.beta['asphalt']:.3f} | {nb[c]} |")
    L += ["", "| day | bags | mean rho RAW | mean rho MATSENSE | mean rho SHUFFLED |", "|---|---:|---:|---:|---:|"]
    for day in sorted({r["day"] for r in rows}):
        rr = [r for r in rows if r["day"] == day]
        L.append(f"| {day} | {len(rr)} | " + " | ".join(f"{np.mean([r[f'rho_{mo}'] for r in rr]):.3f}"
                                                     for mo in ("RAW", "MATSENSE", "SHUFFLED")) + " |")
    (root / "results.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (root / "results.json").write_text(json.dumps({"rows": rows, "tests": tests, "class_medians": med,
                                                   "gates": g}, indent=1))
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    what, root = sys.argv[1], Path(sys.argv[2])
    sys.exit(gates(root) if what == "gates" else analyze(root))
