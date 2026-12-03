#!/usr/bin/env python3
"""Check that the campaign code and the sensing profile in this checkout are the ones the paper's runs used.

    python replication/verify_hashes.py                       code and profile of this checkout
    python replication/verify_hashes.py --runs <campaign dir>  also every run summary of one campaign
                                                               (e.g. campaign/runs/matsense_closedloop_2026-10)

Code. Every run records code_sha256 (campaign/matsense_campaign/__init__.py): the SHA-256 over the name
and bytes of every campaign/*.py and campaign/matsense_campaign/*.py, sorted by path. The value recorded
in the paper's runs is 1965ab80...; it was computed on the machine that ran the campaigns, where one file
(matsense_campaign/scenarios.py) had CRLF line endings and the others LF. Git stores every file with LF,
so a checkout cannot reproduce those exact bytes. This script therefore compares the hash of the files
with every CRLF turned into LF, which is 3a338cbc... both for this repository and for the folder the
campaigns ran from (checked when this script was written). Identical content gives an identical
normalised hash, on any platform and with any Git line-ending setting.

Profile. The SHA-256 of the canonical JSON (sorted keys, no spaces) of the profile file, as
campaign/matsense_campaign/profile.py computes it.

Exit code 1 on any mismatch. Needs only the Python standard library.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CAMPAIGN = ROOT / "campaign"
PROFILE = CAMPAIGN / "config" / "profile_realbag_empirical_v4.json"
RECORDED_CODE = "1965ab803c39ce76d916b148d32c6ca713e1ce36c423dfc452816d7f60f0a601"  # in every run summary
EXPECTED_CODE_LF = "3a338cbc42009f7564f08c1781981bac8365aefd103c7eae0493c0cd2a1c8289"  # same files, LF only
EXPECTED_PROFILE = "e3f9708d9949f889199f69b32932a7aa51e04a16fdf07b7ac53732f594a3d48d"


def code_hash_lf(root: Path) -> str:
    files = sorted(list((root / "matsense_campaign").glob("*.py")) + list(root.glob("*.py")))
    h = hashlib.sha256()
    for f in files:
        h.update(f.name.encode())
        h.update(f.read_bytes().replace(b"\r\n", b"\n"))
    return h.hexdigest()


def profile_hash(path: Path) -> str:
    raw = json.loads(path.read_text(encoding="utf-8"))
    return hashlib.sha256(json.dumps(raw, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=Path, help="a campaign output folder holding runs/<id>/summary.json")
    a = ap.parse_args()

    c = code_hash_lf(CAMPAIGN)
    p = profile_hash(PROFILE)
    ok = c == EXPECTED_CODE_LF and p == EXPECTED_PROFILE
    print(f"code     {'OK  ' if c == EXPECTED_CODE_LF else 'FAIL'} {c}  (LF-normalised; runs record {RECORDED_CODE[:8]}...)")
    print(f"profile  {'OK  ' if p == EXPECTED_PROFILE else 'FAIL'} {p}")

    if a.runs:
        bad, n = [], 0
        for s in sorted((a.runs / "runs").glob("*/summary.json")):
            d = json.loads(s.read_text(encoding="utf-8"))
            n += 1
            if d.get("code_sha256") != RECORDED_CODE or d.get("profile_sha256") != EXPECTED_PROFILE:
                bad.append(s.parent.name)
        good = n > 0 and not bad
        print(f"runs     {'OK  ' if good else 'FAIL'} {n - len(bad)}/{n} summaries record both hashes"
              + (f"; differing: {', '.join(bad[:10])}" if bad else ""))
        ok &= good

    print("ALL PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
