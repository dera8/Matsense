#!/usr/bin/env python3
"""Acquire a short validation sequence for the vehicle part rules (config/parts.yaml).

Same scene as acquire_sequence.py (config, poses along the road, static vehicles,
ego teleported with physics off, lifted spawn), every --every-th pose, plus:

  * an RGB camera at the LiDAR mount with the identity rotation, so a LiDAR point
    projects into the image exactly (pinhole from the camera's own FOV and size);
  * the wheels of every vehicle from CARLA's physics control (centre and radius),
    the exact reference for the tyre rule.

Writes a NEW folder: frames/<frame>.npz (as acquire_sequence.py), rgb/<frame>.png,
actors/<frame>.json (as acquire_sequence.py, plus "wheels": [{centre_sensor, radius_m}]),
manifest.json. Never loads a map, never overwrites, restores the world settings.

    python acquire_parts_check.py --config ../config/phase1.yaml --out ../data/seq_town03_parts_001 --every 5
"""
from __future__ import annotations

import argparse
import json
import queue
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from acquire_sequence import (SEM_DTYPE, actor_record, load_config, poses_along_road,  # noqa: E402
                              sha256_file, to_sensor_frame)

CAM_W, CAM_H, CAM_FOV = 1280, 720, 90.0


def wheel_records(vehicle, carla):
    """Wheel centres (world, metres) and radii (m). CARLA reports them in cm in 0.9.x;
    the unit is chosen by which reading lies next to the vehicle, and recorded."""
    out = []
    loc = vehicle.get_transform().location
    for w in vehicle.get_physics_control().wheels:
        p = w.position
        cm = carla.Location(p.x / 100.0, p.y / 100.0, p.z / 100.0)
        use_cm = cm.distance(loc) < p.distance(loc)
        c = cm if use_cm else p
        out.append({"centre": c, "radius_m": w.radius / 100.0 if use_cm else w.radius,
                    "unit_cm": bool(use_cm)})
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--every", type=int, default=5)
    args = ap.parse_args()

    cfg = load_config(Path(args.config))
    out = Path(args.out)
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite an earlier acquisition")

    import carla
    client = carla.Client(cfg["carla"]["host"], cfg["carla"]["port"])
    client.set_timeout(float(cfg["carla"].get("timeout_s", 30.0)))
    world = client.get_world()
    want = cfg["scene"]["town"]
    have = world.get_map().name.split("/")[-1]
    if want.split("/")[-1] not in have:
        raise SystemExit(f"STOP: open {want} in CARLA (now {have}); this script never loads a map")
    ps = cfg["scene"]["poses"]
    if ps["source"] != "road":
        raise SystemExit("validation acquisition supports poses.source: road only")
    poses = poses_along_road(world.get_map(), int(ps["spawn_index"]), float(ps["step_m"]),
                             int(ps["n_frames"]), float(ps.get("z_offset", 0.0)))[::args.every]

    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 1.0 / float(cfg["carla"]["fps"])
    actors, sensors = [], []
    try:
        world.apply_settings(settings)
        bpl = world.get_blueprint_library()

        def tr_of(p):
            return carla.Transform(carla.Location(x=p["x"], y=p["y"], z=p["z"]),
                                   carla.Rotation(roll=p["roll"], pitch=p["pitch"], yaw=p["yaw"]))

        lifted = dict(poses[0], z=poses[0]["z"] + 0.5)
        ego = world.spawn_actor(bpl.find(cfg["scene"]["ego_blueprint"]), tr_of(lifted))
        actors.append(ego)
        ego.set_simulate_physics(False)
        ego.set_transform(tr_of(poses[0]))

        sv = cfg["scene"].get("static_vehicles", {})
        rng = np.random.default_rng(int(sv.get("seed", 0)))
        path = np.array([[p["x"], p["y"]] for p in poses])
        cands = []
        for s in world.get_map().get_spawn_points():
            dmin = np.min(np.hypot(path[:, 0] - s.location.x, path[:, 1] - s.location.y))
            if float(sv.get("min_distance_m", 4.0)) < dmin < float(sv.get("max_distance_m", 60.0)):
                cands.append(s)
        rng.shuffle(cands)
        vbps = [b for b in bpl.filter("vehicle.*") if int(b.get_attribute("number_of_wheels")) == 4]
        for s in cands[: int(sv.get("count", 0))]:
            a = world.try_spawn_actor(vbps[int(rng.integers(len(vbps)))], s)
            if a is not None:
                actors.append(a)
        world.tick()                                   # let physics settle the wheels, then freeze
        wheels = {a.id: wheel_records(a, carla) for a in actors[1:]}
        for a in actors[1:]:
            a.set_simulate_physics(False)

        lid = cfg["lidar"]
        mount = carla.Transform(carla.Location(*lid["mount_xyz"]))
        queues = {}
        for kind in ("ray_cast", "ray_cast_semantic"):
            bp = bpl.find(f"sensor.lidar.{kind}")
            for k, v in lid["attributes"].items():
                if bp.has_attribute(k):
                    bp.set_attribute(k, str(v))
            s = world.spawn_actor(bp, mount, attach_to=ego)
            q = queue.Queue(); s.listen(q.put); sensors.append(s); queues[kind] = (s, q)
        cbp = bpl.find("sensor.camera.rgb")
        cbp.set_attribute("image_size_x", str(CAM_W)); cbp.set_attribute("image_size_y", str(CAM_H))
        cbp.set_attribute("fov", str(CAM_FOV))
        cam = world.spawn_actor(cbp, mount, attach_to=ego)
        cq = queue.Queue(); cam.listen(cq.put); sensors.append(cam); queues["rgb"] = (cam, cq)

        def take(q, frame, timeout=10.0):
            end = time.time() + timeout
            while time.time() < end:
                m = q.get(timeout=max(0.01, end - time.time()))
                if m.frame == frame:
                    return m
            raise TimeoutError(f"sensor data for frame {frame} not received")

        for d in ("frames", "rgb", "actors"):
            (out / d).mkdir(parents=True, exist_ok=d != "frames")
        index = []
        for _ in range(int(cfg["carla"].get("warmup_ticks", 5))):
            world.tick()
        for p in poses:
            ego.set_transform(tr_of(p))
            frame = world.tick()
            raw = take(queues["ray_cast"][1], frame)
            sem = take(queues["ray_cast_semantic"][1], frame)
            img = take(queues["rgb"][1], frame)
            pts = np.frombuffer(raw.raw_data, dtype=np.float32).reshape(-1, 4)
            semd = np.frombuffer(sem.raw_data, dtype=SEM_DTYPE).copy()
            s_tr = queues["ray_cast"][0].get_transform()
            w2s = np.array(s_tr.get_inverse_matrix())
            ch = np.array([raw.get_point_count(c) for c in range(raw.channels)], dtype=np.int32)
            np.savez_compressed(out / "frames" / f"{frame:08d}.npz", raw_xyz=pts[:, :3].copy(),
                                raw_intensity=pts[:, 3].copy(), sem=semd, channel_counts=ch,
                                sensor_to_world=np.array(s_tr.get_matrix()), pose_id=str(p["id"]))
            img.save_to_disk(str(out / "rgb" / f"{frame:08d}.png"))
            recs = []
            for a in actors[1:]:
                r = actor_record(a, w2s, s_tr.rotation.yaw)
                r["wheels"] = [{"centre_sensor": to_sensor_frame(w2s, w["centre"]), "radius_m": w["radius_m"],
                                "unit_cm": w["unit_cm"]} for w in wheels[a.id]]
                recs.append(r)
            (out / "actors" / f"{frame:08d}.json").write_text(json.dumps(recs, indent=1))
            index.append({"frame": frame, "pose_id": p["id"], "n_raw": int(pts.shape[0])})
            print(f"  frame {frame}  pose {p['id']}  raw {pts.shape[0]}", flush=True)

        (out / "manifest.json").write_text(json.dumps({
            "tool": "evaluation_v2/phase1/acquire_parts_check.py", "tool_sha256": sha256_file(Path(__file__)),
            "config": cfg, "carla_client_version": client.get_client_version(),
            "carla_server_version": client.get_server_version(), "map": world.get_map().name,
            "every": args.every, "camera": {"w": CAM_W, "h": CAM_H, "fov_deg": CAM_FOV,
                                            "mount_xyz": lid["mount_xyz"], "rotation": [0, 0, 0]},
            "static_vehicles": len(actors) - 1, "frames": index,
            "created": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=1, default=str))
        print(f"\n  {len(index)} frames, {len(actors) - 1} static vehicles -> {out}")
    finally:
        for s in sensors:
            try:
                s.stop(); s.destroy()
            except Exception:
                pass
        for a in actors:
            try:
                a.destroy()
            except Exception:
                pass
        world.apply_settings(original)
    return 0


if __name__ == "__main__":
    sys.exit(main())
