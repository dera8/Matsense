#!/usr/bin/env python3
"""Regenerate every stored result table of E3, E4, E5, E7, E8a and E8b from the run-records archive and
compare it with replication/results.

    python replication/check_tables.py --records matsense_run_records.zip [--work <empty dir>]

Works in a scratch folder (a temporary one unless --work is given): it copies campaign/, replication/ and
the evaluation_v2 code there, unzips the archive into it, runs the analysis scripts the paper used
(campaign/analyze.py, tools/analyze_primary.py, tools/analyze_ablation.py, replication/a12.py,
evaluation_v2/phase2/pool_detector.py, evaluation_v2/phase3/pool_aeb.py) and compares each output with
the stored copy, ignoring only line endings. The checkout itself is never written. Needs numpy, pandas
and scipy (campaign/requirements.txt). Exit code 1 if any table differs or a script fails.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "replication" / "results"

CAMPAIGNS = [  # config, campaign output, results folder, extra analysis tool
    ("config/campaign.json", "matsense_closedloop_2026-10", "E3_closed_loop_LAV", "tools/analyze_primary.py"),
    ("experiments/ablation/campaign.json", "matsense_ablation_2026-10", "E4_ablation", "tools/analyze_ablation.py"),
    ("experiments/second_agent/campaign.json", "matsense_tfpp_2026-11", "E5_second_agent_TFPP", "tools/analyze_primary.py"),
    ("experiments/camera_zero/campaign.json", "matsense_camzero_2026-10", "E7_camera_removed", None),
]
AEB_ROOTS = ["aeb_town03_r2", "aeb_town10hd_r2", "aeb_town05_r2", "aeb_town01_r2"]


def same_text(a: Path, b: Path) -> bool:
    return a.read_bytes().replace(b"\r\n", b"\n") == b.read_bytes().replace(b"\r\n", b"\n")


def run(cmd, cwd: Path) -> bool:
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    r = subprocess.run([sys.executable, *cmd], cwd=cwd, env=env, capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    if r.returncode != 0:
        print(f"  FAIL  {' '.join(cmd)}\n{r.stderr[-1500:]}")
    return r.returncode == 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--records", type=Path, required=True, help="the run-records zip")
    ap.add_argument("--work", type=Path, help="an empty folder to work in (default: a temporary folder)")
    a = ap.parse_args()

    if a.work:
        if a.work.exists() and any(a.work.iterdir()):
            raise SystemExit(f"STOP: {a.work} is not empty")
        a.work.mkdir(parents=True, exist_ok=True)
        work = a.work
    else:
        work = Path(tempfile.mkdtemp(prefix="matsense_check_"))
    print(f"working in {work}")
    ignore = shutil.ignore_patterns("runs", "__pycache__", "data")
    shutil.copytree(ROOT / "campaign", work / "campaign", ignore=ignore)
    shutil.copytree(ROOT / "replication", work / "replication", ignore=ignore)
    for d in ("phase1", "phase2", "phase3", "config"):
        shutil.copytree(ROOT / "evaluation_v2" / d, work / "evaluation_v2" / d, ignore=ignore)
    with zipfile.ZipFile(a.records) as z:
        z.extractall(work)

    ok = True

    def compare(produced: Path, stored: Path):
        nonlocal ok
        if not produced.exists():
            print(f"  MISSING {produced.relative_to(work)}")
            ok = False
        elif same_text(produced, stored):
            print(f"  same  {stored.relative_to(RESULTS)}")
        else:
            print(f"  DIFF  {stored.relative_to(RESULTS)}")
            ok = False

    camp = work / "campaign"
    for cfg, name, dest, tool in CAMPAIGNS:
        print(f"{dest}:")
        ok &= run(["analyze.py", "--config", cfg], camp)
        if tool:
            ok &= run([tool, "--config", cfg], camp)
        for stored in sorted((RESULTS / dest).iterdir()):
            if stored.suffix in (".csv", ".md") and stored.name not in ("a12.csv", "manifest.csv"):
                compare(camp / "runs" / name / "analysis" / stored.name, stored)
        compare(camp / "runs" / name / "manifest.csv", RESULTS / dest / "manifest.csv")

    print("A12 (E3, E4, E5, E7):")
    ok &= run(["replication/a12.py", "--results", str(RESULTS), "--out", str(work / "a12")], work)
    compare(work / "a12" / "a12_lav.csv", RESULTS / "E3_closed_loop_LAV" / "a12.csv")
    compare(work / "a12" / "a12_tfpp.csv", RESULTS / "E5_second_agent_TFPP" / "a12.csv")

    ev = work / "evaluation_v2"
    print("E8a_detector_open_loop:")
    ok &= run(["phase2/pool_detector.py", "data"], ev)
    compare(ev / "data" / "detector_pooled.md", RESULTS / "E8a_detector_open_loop" / "detector_pooled.md")
    print("E8b_emergency_braking:")
    ok &= run(["phase3/pool_aeb.py", "data", *AEB_ROOTS], ev)
    compare(ev / "data" / "aeb_results.md", RESULTS / "E8b_emergency_braking" / "aeb_results.md")
    j1 = json.loads((ev / "data" / "aeb_results.json").read_text(encoding="utf-8"))
    j2 = json.loads((RESULTS / "E8b_emergency_braking" / "aeb_results.json").read_text(encoding="utf-8"))
    print(f"  {'same' if j1 == j2 else 'DIFF'}  E8b_emergency_braking/aeb_results.json")
    ok &= j1 == j2

    print("ALL TABLES REPRODUCED" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
