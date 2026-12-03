#!/usr/bin/env python3
"""Run the SFA3D BEV detector (KITTI weights, unchanged) on every mode of a paired dataset.

SFA3D reads a BEV with three channels: height and intensity of the TOPMOST return of each 5 cm cell,
and point density. The intensity channel is the only one that differs between modes (coordinates are
identical), so any difference in detections is caused by intensity alone.

Adaptation to CARLA, the same for every mode: CARLA's sensor frame has y to the right, KITTI's to the
left (y is negated); the KITTI LiDAR sits 1.73 m above the road, ours at the mount height, so z is
shifted by mount_z - 1.73 to put the road where the network expects it. Weights, thresholds and BEV
construction are SFA3D's own (front and back 50 x 50 m windows, as its demo_2_sides.py).

A detection is "on a vehicle" when >= --min-veh-points returns tagged vehicle (CARLA 14-16) fall in its
BEV footprint; otherwise it is counted as off-vehicle (a likely false positive).

Writes <dataset>/sfa/<MODE>.json (refuses to overwrite) with per-frame detections in the CARLA sensor frame.
Run with the sam3 env (torch, cv2):
    python sfa_detect.py ../data/parts_town03_003 --sfa C:/Users/debor/Desktop/carla/SFA3D --mount-z 2.4
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np


def load_sfa(sfa_root: Path, device):
    import torch
    from easydict import EasyDict as edict
    sys.path.insert(0, str(sfa_root / "sfa"))
    import config.kitti_config as cnf  # noqa: E402
    from data_process.kitti_bev_utils import makeBEVMap  # noqa: E402
    from data_process.kitti_data_utils import get_filtered_lidar  # noqa: E402
    from models.model_utils import create_model  # noqa: E402
    from utils.evaluation_utils import decode, post_processing  # noqa: E402
    from utils.torch_utils import _sigmoid  # noqa: E402

    c = edict(arch="fpn_resnet_18", K=50, peak_thresh=0.2, input_size=(608, 608), hm_size=(152, 152),
              down_ratio=4, max_objects=50, imagenet_pretrained=False, head_conv=64, num_classes=3,
              num_center_offset=2, num_z=1, num_dim=3, num_direction=2, pretrained_path=None)
    c.heads = {"hm_cen": 3, "cen_offset": 2, "direction": 2, "z_coor": 1, "dim": 3}
    model = create_model(c)
    ck = sfa_root / "checkpoints" / "fpn_resnet_18" / "fpn_resnet_18_epoch_300.pth"
    model.load_state_dict(torch.load(ck, map_location="cpu", weights_only=True))
    model = model.to(device).eval()

    def detect(pts_kitti):
        out = []
        for front in (True, False):
            b = cnf.boundary if front else cnf.boundary_back
            bev = torch.from_numpy(makeBEVMap(get_filtered_lidar(pts_kitti.copy(), b), b))
            if not front:
                bev = torch.flip(bev, [1, 2])
            with torch.no_grad():
                o = model(bev.unsqueeze(0).to(device).float())
                o["hm_cen"] = _sigmoid(o["hm_cen"]); o["cen_offset"] = _sigmoid(o["cen_offset"])
                d = decode(o["hm_cen"], o["cen_offset"], o["direction"], o["z_coor"], o["dim"], K=c.K)
            d = post_processing(d.cpu().numpy().astype(np.float32), c.num_classes, c.down_ratio, c.peak_thresh)[0]
            for cls_id in range(c.num_classes):
                for det in d[cls_id]:
                    score, bx, by, bz, h, w, l, yaw = [float(v) for v in det]
                    x = by / cnf.BEV_HEIGHT * cnf.bound_size_x + cnf.boundary["minX"]
                    y = bx / cnf.BEV_WIDTH * cnf.bound_size_y + cnf.boundary["minY"]
                    z = bz + cnf.boundary["minZ"]
                    ww = w / cnf.BEV_WIDTH * cnf.bound_size_y
                    ll = l / cnf.BEV_HEIGHT * cnf.bound_size_x
                    yaw = -yaw
                    if not front:                       # flipped back window -> real coordinates
                        x, y, yaw = -x, -y, yaw + math.pi
                    out.append({"cls": cls_id, "score": score, "x": x, "y": y, "z": z, "h": h, "w": ww,
                                "l": ll, "yaw": yaw, "front": front})
        return out

    return detect


def in_box(px, py, d):
    c, s = math.cos(d["yaw"]), math.sin(d["yaw"])
    dx, dy = px - d["x"], py - d["y"]
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return (np.abs(lx) <= d["l"] / 2) & (np.abs(ly) <= d["w"] / 2)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--sfa", required=True)
    ap.add_argument("--mount-z", type=float, required=True)
    ap.add_argument("--modes", nargs="*", default=None)
    ap.add_argument("--min-veh-points", type=int, default=5)
    ap.add_argument("--intensity-scale", type=float, default=1.0,
                    help="one global factor on every return of every mode, to bring CARLA's near-saturated "
                         "intensity (median ~0.96) into the range SFA3D was trained on; it does not change "
                         "the ratios between modes")
    ap.add_argument("--tag", default="", help="suffix of the output folder: sfa<tag>")
    ap.add_argument("--min-range", type=float, default=0.0,
                    help="drop returns closer than this (the ego's own body), the same in every mode")
    args = ap.parse_args()
    import torch
    root = Path(args.dataset)
    out = root / f"sfa{args.tag}"
    if out.exists():
        raise SystemExit(f"{out} exists: refusing to overwrite")
    out.mkdir()
    modes = args.modes or sorted(p.name for p in (root / "modes").iterdir() if p.is_dir())
    detect = load_sfa(Path(args.sfa), torch.device("cuda" if torch.cuda.is_available() else "cpu"))
    dz = args.mount_z - 1.73
    labels = sorted((root / "labels").glob("*.npz"))
    for mode in modes:
        res = []
        for lp in labels:
            L = np.load(lp)
            m = np.load(root / "modes" / mode / lp.name)
            xyz, inten = m["xyz"].astype(np.float64), m["intensity"].astype(np.float64)
            ok = np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) >= args.min_range)
            # CARLA sensor frame (x fwd, y right, z up) -> KITTI velodyne (y left), road at -1.73 m
            P = np.c_[xyz[ok, 0], -xyz[ok, 1], xyz[ok, 2] + dz,
                      np.clip(inten[ok] * args.intensity_scale, 0.0, 1.0)].astype(np.float32)
            dets = detect(P)
            veh = ok & np.isin(L["tag"], [14, 15, 16]) & L["matched"]
            vx, vy = xyz[veh, 0], -xyz[veh, 1]
            for d in dets:
                d["veh_points"] = int(np.sum(in_box(vx, vy, d)))
                d["on_vehicle"] = d["veh_points"] >= args.min_veh_points
                d["y"] = -d["y"]; d["yaw"] = -d["yaw"]          # back to the CARLA sensor frame
            res.append({"frame": lp.stem, "detections": dets})
        (out / f"{mode}.json").write_text(json.dumps({"mode": mode, "mount_z": args.mount_z, "dz": dz,
                                                      "min_veh_points": args.min_veh_points, "min_range": args.min_range, "intensity_scale": args.intensity_scale,
                                                      "frames": res}))
        n = [len([d for d in f["detections"] if d["cls"] == 1]) for f in res]
        nv = [len([d for d in f["detections"] if d["cls"] == 1 and d["on_vehicle"]]) for f in res]
        print(f"  {mode:16s} car detections/frame {np.mean(n):.2f}  on vehicle {np.mean(nv):.2f}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
