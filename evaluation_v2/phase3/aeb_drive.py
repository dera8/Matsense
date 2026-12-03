#!/usr/bin/env python3
"""Drive-through passes of the AEB scenarios (config/closed_loop_aeb_plan.md).

One pass per instance, without braking, up to the no-brake collision time (S1-S3) or S0_LENGTH / v (S0).
Scene: target (S1-S3, physics off, moved by the script in S3), 25 parked vehicles 4-60 m from the path
(seed 7, physics off), ego kinematic along the lane centre, KITTI-like LiDAR + semantic LiDAR
(config/phase1_kitti.yaml). Per frame: frames/<n>.npz with xyz, intensity, tag, matched (association as
make_modes.py, tolerance from the config) and the target box in the sensor frame. manifest.json last.

run_pass() is shared with aeb_closed_loop_check.py: given a `perceive` callable, it brakes online.
Never loads a map, never overwrites (an instance whose folder exists is skipped), restores the world settings.

    python aeb_drive.py --scenarios ../data/aeb_town03/scenarios.json --config ../config/phase1_kitti.yaml
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "phase1"))
from aeb_common import DT, T_LAT, boxes_overlap, ego_state, no_brake_end, path_pose, target_lateral, target_state  # noqa: E402
from acquire_sequence import SEM_DTYPE, load_config, sha256_file  # noqa: E402
from modes import CAMPAIGN  # noqa: E402,F401  (puts the campaign package on sys.path)
from matsense_campaign.association import match_tags  # noqa: E402

PARKED = {"count": 25, "seed": 7, "min_m": 4.0, "max_m": 60.0}
EGO_BP = "vehicle.lincoln.mkz_2020"


def bb_of(actor) -> dict:
    b = actor.bounding_box
    return {"loc": [b.location.x, b.location.y, b.location.z], "ext": [b.extent.x, b.extent.y, b.extent.z]}


def run_pass(client, world, carla, inst: dict, site: dict, cfg: dict, record_dir: Path | None = None,
             perceive=None, log=print) -> dict:
    """Run one instance. Without `perceive`: no braking, frames recorded to record_dir.
    With `perceive(frame_dict) -> bool`: the AEB brakes online from the first True (closed loop)."""
    path = site["path"]
    tol = float(cfg["modes"]["tolerance_deg"])
    original = world.get_settings()
    st = world.get_settings(); st.synchronous_mode = True; st.fixed_delta_seconds = DT
    actors, sensors = [], []
    m = world.get_map()

    def tr(x, y, z, yaw, pitch=0.0):
        return carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw))

    def place(actor, s, lateral=0.0):
        x, y, z, yaw, pitch = path_pose(path, s, lateral)
        actor.set_transform(tr(x, y, z, yaw, pitch))

    def spawn_lifted(bp, x, y, z, yaw, pitch=0.0, lifts=(0.5,)):
        a = None
        for lift in lifts:                 # the spawn check only; the final pose is on the road either way
            a = world.try_spawn_actor(bp, tr(x, y, z + lift, yaw, pitch))
            if a is not None:
                break
        if a is not None:
            a.set_simulate_physics(False)
            a.set_transform(tr(x, y, z, yaw, pitch))
            actors.append(a)
        return a

    try:
        world.apply_settings(st)
        bpl = world.get_blueprint_library()
        x0, y0, z0, yaw0, p0 = path_pose(path, 0.0)
        ego = spawn_lifted(bpl.find(EGO_BP), x0, y0, z0, yaw0, p0)
        if ego is None:
            raise RuntimeError("ego spawn failed")
        tgt = None
        if inst["scenario"] != "S0":
            ts, _ = target_state(inst, 0.0)
            xt, yt, zt, yawt, pt = path_pose(path, ts, target_lateral(inst))
            # amendment 8: the target alone may spawn higher (S2 next to a kerb); parked vehicles keep 0.5 m
            tgt = spawn_lifted(bpl.find(inst["blueprint"]), xt, yt, zt, yawt, pt, lifts=(0.5, 1.0, 2.0))
            if tgt is None:
                raise RuntimeError("target spawn failed")
        ego_bb = bb_of(ego); tgt_bb = bb_of(tgt) if tgt else None
        t_end = no_brake_end(inst, path, ego_bb, tgt_bb)

        # parked vehicles, the same for every instance of the site
        P = np.c_[path["x"], path["y"]]
        cands = []
        for sp in m.get_spawn_points():
            d = float(np.min(np.hypot(P[:, 0] - sp.location.x, P[:, 1] - sp.location.y)))
            if PARKED["min_m"] < d < PARKED["max_m"]:
                cands.append(sp)
        rng = np.random.default_rng(PARKED["seed"])
        rng.shuffle(cands)
        vbps = sorted([b for b in bpl.filter("vehicle.*") if int(b.get_attribute("number_of_wheels")) == 4],
                      key=lambda b: b.id)
        n_parked = 0
        for sp in cands[:PARKED["count"]]:
            bp = vbps[int(rng.integers(len(vbps)))]
            g = m.get_waypoint(sp.location, project_to_road=True)
            z = g.transform.location.z if g is not None else sp.location.z
            if spawn_lifted(bp, sp.location.x, sp.location.y, z, sp.rotation.yaw) is not None:
                n_parked += 1

        lid = cfg["lidar"]
        mount = carla.Transform(carla.Location(*lid["mount_xyz"]))
        qs = {}
        for kind in ("ray_cast", "ray_cast_semantic"):
            bp = bpl.find(f"sensor.lidar.{kind}")
            for k, v in lid["attributes"].items():
                if bp.has_attribute(k):
                    bp.set_attribute(k, str(v))
            s = world.spawn_actor(bp, mount, attach_to=ego)
            q = queue.Queue(); s.listen(q.put); sensors.append(s); qs[kind] = (s, q)

        def take(q, frame, timeout=20.0):
            end = time.time() + timeout
            while time.time() < end:
                msg = q.get(timeout=max(0.01, end - time.time()))
                if msg.frame == frame:
                    return msg
            raise TimeoutError(f"sensor data for frame {frame} not received")

        if record_dir is not None:
            (record_dir / "frames").mkdir(parents=True)
        for _ in range(int(cfg["carla"].get("warmup_ticks", 5))):
            world.tick()

        v = inst["v"]
        trig, t_brake, n, sim_overlap = None, None, 0, False
        n_last = int(math.floor(t_end / DT + 1e-9))
        while True:
            t = n * DT
            se, ve = ego_state(t, v, t_brake)
            place(ego, se)
            if tgt is not None:
                place(tgt, target_state(inst, t)[0], target_lateral(inst))
            frame = world.tick()
            raw = take(qs["ray_cast"][1], frame); sem = take(qs["ray_cast_semantic"][1], frame)
            pts = np.frombuffer(raw.raw_data, dtype=np.float32).reshape(-1, 4)
            semd = np.frombuffer(sem.raw_data, dtype=SEM_DTYPE)
            xyz, inten = pts[:, :3].copy(), pts[:, 3].copy()
            tags, matched = match_tags(xyz, semd, tol)
            s_tr = qs["ray_cast"][0].get_transform()
            w2s = np.array(s_tr.get_inverse_matrix())
            tbox = None
            if tgt is not None:
                ttr = tgt.get_transform()
                c = ttr.transform(tgt.bounding_box.location)
                pc = w2s @ np.array([c.x, c.y, c.z, 1.0])
                tbox = [float(pc[0]), float(pc[1]), float(pc[2]),
                        (ttr.rotation.yaw - s_tr.rotation.yaw + 180.0) % 360.0 - 180.0] + tgt_bb["ext"]
                eb = ego.bounding_box; ex = ego.get_transform()
                ce = ex.transform(eb.location)
                sim_overlap |= boxes_overlap((ce.x, ce.y, ex.rotation.yaw, eb.extent.x, eb.extent.y),
                                             (c.x, c.y, ttr.rotation.yaw, tgt_bb["ext"][0], tgt_bb["ext"][1]))
            fr = {"n": n, "xyz": xyz, "intensity": inten, "tag": tags.astype(np.uint8), "matched": matched,
                  "target_sensor": np.array(tbox if tbox else [np.nan] * 7, dtype=np.float64)}
            if record_dir is not None and trig is None:
                np.savez_compressed(record_dir / "frames" / f"{n:04d}.npz", **{k: v_ for k, v_ in fr.items() if k != "n"})
            if perceive is not None and trig is None and perceive(fr):
                trig = n; t_brake = n * DT + T_LAT
            n += 1
            if perceive is None and n > n_last:
                break
            if perceive is not None:
                if trig is None and n > n_last:
                    break                                   # never triggered: the no-brake end
                if trig is not None and ve <= 0 and (tgt is None or target_state(inst, t)[1] <= 0):
                    break
        res = {"instance": inst["id"], "t_end": t_end, "n_frames": n_last + 1 if perceive is None else n,
               "ego_bb": ego_bb, "tgt_bb": tgt_bb, "ego_front": ego_bb["loc"][0] + ego_bb["ext"][0],
               "parked": n_parked, "trigger_frame": trig, "sim_overlap": bool(sim_overlap),
               "final_ego_s": ego_state(1e6 if trig is not None else t_end, v, t_brake)[0],
               "weather": str(world.get_weather())}
        return res
    finally:
        for s in sensors:
            try:
                s.stop(); s.destroy()
            except Exception:
                pass
        # an actor spawned in synchronous mode and destroyed before any tick can survive the destroy:
        # tick, destroy in one batch, tick, restore the settings, then check and destroy again if needed
        ids = [a.id for a in actors]
        try:
            world.tick()
        except Exception:
            pass
        try:
            client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], True)
        except Exception:
            pass
        world.apply_settings(original)
        still = []
        for _ in range(10):                # a destroyed actor stays listed for a moment: wait, retry
            time.sleep(0.5)
            still = [a for a in world.get_actors(ids) if a.is_alive] if ids else []
            if not still:
                break
            for a in still:
                try:
                    a.destroy()
                except Exception:
                    pass
        if still:
            raise SystemExit(f"STOP: actors left in the world after the pass: {[a.id for a in still]}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenarios", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--only", nargs="*", default=None, help="instance ids (default: all)")
    ap.add_argument("--out", default=None, help="passes folder (default: <scenarios dir>/passes)")
    args = ap.parse_args()
    sc = json.loads(Path(args.scenarios).read_text())
    cfg = load_config(Path(args.config))
    out = Path(args.out) if args.out else Path(args.scenarios).parent / "passes"
    import carla
    client = carla.Client(cfg["carla"]["host"], cfg["carla"]["port"]); client.set_timeout(30.0)
    if client.get_client_version() != client.get_server_version():
        raise SystemExit(f"STOP: carla client {client.get_client_version()} != server {client.get_server_version()}")
    world = client.get_world()
    if world.get_map().name.split("/")[-1] != sc["town"]:
        raise SystemExit(f"STOP: open {sc['town']} in CARLA; this script never loads a map")
    sites = {s["site"]: s for s in sc["sites"]}
    todo = [i for i in sc["instances"] if args.only is None or i["id"] in args.only]
    for k, inst in enumerate(todo):
        d = out / inst["id"]
        if d.exists():
            print(f"[skip] {d} exists"); continue
        t0 = time.time()
        try:
            res = run_pass(client, world, carla, inst, sites[inst["site"]], cfg, record_dir=d)
        except RuntimeError as e:          # e.g. the target cannot be spawned there: instance not run, recorded
            d.mkdir(parents=True, exist_ok=True)
            (d / "failed.json").write_text(json.dumps({"instance": inst["id"], "error": str(e),
                                                       "created": time.strftime("%Y-%m-%d %H:%M:%S")}))
            print(f"[{k + 1}/{len(todo)}] {inst['id']}: NOT RUN ({e})", flush=True)
            continue
        res.update(tool="evaluation_v2/phase3/aeb_drive.py", tool_sha256=sha256_file(Path(__file__)),
                   scenarios_sha256=sha256_file(Path(args.scenarios)), instance_def=inst, config=cfg,
                   carla_client_version=client.get_client_version(),
                   carla_server_version=client.get_server_version(), map=world.get_map().name,
                   created=time.strftime("%Y-%m-%d %H:%M:%S"))
        (d / "manifest.json").write_text(json.dumps(res, indent=1, default=str))
        print(f"[{k + 1}/{len(todo)}] {inst['id']}: {res['n_frames']} frames, parked {res['parked']}, "
              f"{time.time() - t0:.0f} s", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
