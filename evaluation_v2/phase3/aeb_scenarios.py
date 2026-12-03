#!/usr/bin/env python3
"""Sites and scenario instances for the map open in CARLA (config/closed_loop_aeb_plan.md).

Sites: candidates round(N/5) * j mod N, j = 1..5; a candidate is accepted when the lane ahead is a driving
lane (junctions crossed on the straightest successor, amendment 6) with a heading change < 5 deg over PATH_LENGTH m; a rejected one is replaced by the next
spawn index, up to round(N/5) - 1 tries (amendment 4). Instances per site: S0 at 30/50 km/h, S1-S3 at
30/50 km/h x 4 target blueprints (a missing blueprint is replaced by the next listed one, recorded).

Reads the map only: never loads a map, never spawns anything. Writes <out>/scenarios.json (refuses to overwrite).

    python aeb_scenarios.py --town Town03 --out ../data/aeb_town03
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aeb_common import PATH_LENGTH, PATH_STEP  # noqa: E402

N_SITES = 5
MAX_HEADING_DEG = 5.0
SPEEDS_KMH = (30, 50)
TARGETS = ["vehicle.tesla.model3", "vehicle.toyota.prius", "vehicle.mini.cooper_s", "vehicle.nissan.patrol"]
SPARE_TARGETS = ["vehicle.audi.a2", "vehicle.citroen.c3", "vehicle.ford.mustang", "vehicle.seat.leon"]


def lane_path(world_map, sp, carla):
    """Waypoints every PATH_STEP m for PATH_LENGTH m from the spawn point; None and a reason if rejected."""
    wp = world_map.get_waypoint(sp.location, project_to_road=True, lane_type=carla.LaneType.Driving)
    if wp is None:
        return None, "no driving lane"
    rows, yaw0 = [], wp.transform.rotation.yaw
    n = int(round(PATH_LENGTH / PATH_STEP)) + 1
    n_junction = 0
    for k in range(n):
        n_junction += int(wp.is_junction)
        if wp.lane_type != carla.LaneType.Driving:
            return None, f"not a driving lane at {k * PATH_STEP:.1f} m"
        d = (wp.transform.rotation.yaw - yaw0 + 180.0) % 360.0 - 180.0
        if abs(d) >= MAX_HEADING_DEG:
            return None, f"heading change {d:.1f} deg at {k * PATH_STEP:.1f} m"
        tr = wp.transform
        rows.append((k * PATH_STEP, tr.location.x, tr.location.y, tr.location.z, tr.rotation.yaw, tr.rotation.pitch))
        if k == n - 1:
            break
        nxt = wp.next(PATH_STEP)
        if not nxt:
            return None, f"lane ends at {k * PATH_STEP:.1f} m"
        # amendment 6: through a junction, follow the straightest successor (heading still checked)
        wp = min(nxt, key=lambda w: abs((w.transform.rotation.yaw - wp.transform.rotation.yaw + 180.0) % 360.0 - 180.0))
    return {"s": [r[0] for r in rows], "x": [r[1] for r in rows], "y": [r[2] for r in rows],
            "z": [r[3] for r in rows], "yaw": [r[4] for r in rows], "pitch": [r[5] for r in rows],
            "road_id": wp.road_id, "lane_id": wp.lane_id, "junction_waypoints": n_junction}, "ok"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--town", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    args = ap.parse_args()
    out = Path(args.out)
    if (out / "scenarios.json").exists():
        raise SystemExit(f"{out / 'scenarios.json'} exists: refusing to overwrite")

    import carla
    client = carla.Client(args.host, args.port); client.set_timeout(30.0)
    cv, sv = client.get_client_version(), client.get_server_version()
    if cv != sv:
        raise SystemExit(f"STOP: carla client {cv} != server {sv}")
    world = client.get_world()
    have = world.get_map().name.split("/")[-1]
    if have != args.town:
        raise SystemExit(f"STOP: open {args.town} in CARLA (now {have}); this script never loads a map")
    m = world.get_map()
    sps = m.get_spawn_points()
    N = len(sps); stride = round(N / 5)

    bpl = world.get_blueprint_library()
    targets, substitutions = [], []
    spare = [b for b in SPARE_TARGETS if bpl.filter(b)]
    for b in TARGETS:
        if bpl.filter(b):
            targets.append(b)
        else:
            r = spare.pop(0); targets.append(r); substitutions.append({"missing": b, "used": r})

    sites, log = [], []
    for j in range(1, N_SITES + 1):
        base = (stride * j) % N
        for t in range(stride):
            idx = (base + t) % N
            path, why = lane_path(m, sps[idx], carla)
            log.append({"candidate": base, "spawn_index": idx, "result": why})
            if path is not None and idx not in [s["spawn_index"] for s in sites]:
                sites.append({"site": f"{args.town.lower()}_p{idx}", "spawn_index": idx, "candidate": base,
                              "replaced": t > 0, "path": path})
                break
        else:
            log.append({"candidate": base, "result": "no accepted spawn point within the tries"})

    insts = []
    for s in sites:
        for v in SPEEDS_KMH:
            insts.append({"id": f"{s['site']}_S0_v{v}", "site": s["site"], "scenario": "S0", "v_kmh": v,
                          "v": v / 3.6, "blueprint": None})
        for sc in ("S1", "S2", "S3"):
            for v in SPEEDS_KMH:
                for b in targets:
                    insts.append({"id": f"{s['site']}_{sc}_v{v}_{b.split('.')[-1]}", "site": s["site"],
                                  "scenario": sc, "v_kmh": v, "v": v / 3.6, "blueprint": b})
    out.mkdir(parents=True, exist_ok=True)
    (out / "scenarios.json").write_text(json.dumps({
        "town": args.town, "map": m.name, "n_spawn_points": N, "stride": stride,
        "carla_client_version": cv, "carla_server_version": sv,
        "targets": targets, "target_substitutions": substitutions, "selection_log": log,
        "sites": sites, "instances": insts}, indent=1))
    print(f"{args.town}: N = {N}, {len(sites)} sites "
          f"({', '.join(str(s['spawn_index']) + ('*' if s['replaced'] else '') for s in sites)}), "
          f"{len(insts)} instances -> {out / 'scenarios.json'}")
    if substitutions:
        print("  substitutions:", substitutions)
    return 0


if __name__ == "__main__":
    sys.exit(main())
