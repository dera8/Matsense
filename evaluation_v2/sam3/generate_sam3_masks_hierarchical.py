# evaluation_v2 copy of generate_sam3_masks_hierarchical.py.
# Source: reconstruction in Downloads/sam3_sessione.zip (PROVENIENZA.txt), 297 of 316 lines recovered
# from the Linux machine's script. The 19 missing lines (231, 233-239, 241-242, 244-249: parent loop and
# the head of the part loop) were COMPLETED here from the docstring and the surrounding code, and are
# marked "# COMPLETED". This is therefore NOT byte-identical to the script behind the published masks.
#!/usr/bin/env python3
"""SAM3 masks with containment-constrained part segmentation.

The packaged generate_sam3_global_masks.py prompts every class over the WHOLE
frame and then resolves conflicts by subtraction. That is why the hard classes
come out thin: "car windshield" competes with building windows across the entire
image, "car tire" is searched in the sky as well as under the cars, and car_paint
is whatever survives the subtractions. In the shipped calibration this left
car_glass with 58k points against 1.26M for car_paint - so few, and so noisy,
that car_glass ended up excluded from the profile altogether.

Here parts are found INSIDE their parent instead:

  1. parents first - "car" and "building facade" - which SAM3 finds reliably
  2. parts are prompted, then each returned instance is kept only if enough of
     it falls inside a parent instance (--containment). A window on a facade can
     no longer be counted as car glass, and vice versa.
  3. car_paint is defined as car MINUS (glass + tire) rather than prompted, so
     it inherits the parent's precision
  4. size caps are expressed as a fraction OF THE PARENT, not of the frame:
     "glass is at most 45% of this car" means something, "at most 18% of the
     image" does not

Because containment supplies the precision, part prompts can run at a lower
score threshold (--part-score-thr) to recover the recall the global version
loses. Glass stays optically specular and so remains unsuitable for the
Lambertian reflectance correction - better masks do not change that - but the
tire is diffuse, easy to segment, and currently averaged away inside `car`.

Writes the same directory layout as the original script, so downstream
per-point export is unchanged.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from PIL import Image

try:
    from tqdm import tqdm
except ImportError:                                          # optional
    def tqdm(x, **kw):
        return x

from transformers import Sam3Model, Sam3Processor

DEVICE = "cuda" if torch.cuda.is_available() else "cpu"

PARENT_PROMPTS = {
    "car": ["car", "parked car", "vehicle", "automobile", "van", "suv"],
    "building": ["building facade wall", "exterior building facade",
                 "building front wall", "house facade"],
}

PART_PROMPTS = {
    "car_glass": ["car windshield", "car window glass", "vehicle windows",
                  "rear windshield", "side window of a car"],
    "car_tire": ["car tire", "vehicle wheel tire", "rubber tire", "wheel of a car"],
    "building_glass": ["building windows", "building window glass",
                       "window pane on a facade", "glazed window"],
}
PART_PARENT = {"car_glass": "car", "car_tire": "car", "building_glass": "building"}

# cap as a fraction OF THE PARENT mask, not of the frame
PART_MAX_FRACTION_OF_PARENT = {"car_glass": 0.45, "car_tire": 0.25, "building_glass": 0.60}

STANDALONE_PROMPTS = {
    "vegetation": ["vegetation", "tree", "trees", "foliage", "leaves", "bush"],
    "asphalt": ["road", "street", "road surface", "asphalt road", "driveway"],
}
ASPHALT_FALLBACK = ["ground", "floor", "concrete ground", "stone ground"]
ASPHALT_FALLBACK_MIN_COV_PCT = 1.0

OUT_CLASSES = ["asphalt", "building_wall", "building_glass", "building",
               "car_paint", "car_glass", "car_tire", "car", "vegetation"]


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--images", required=True, help="directory of RGB frames")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--model", default="facebook/sam3")
    ap.add_argument("--resume", action="store_true",
                    help="skip frames whose masks are already complete for every "
                         "output class")
    ap.add_argument("--local-only", action="store_true",
                    help="skip the hub and load from the HF cache. The fallback "
                         "happens automatically on a hub error; this forces it, "
                         "which is faster and works offline.")
    ap.add_argument("--glob", default="*.png")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--max-side", type=int, default=0, help="downscale for inference (0 = full)")
    ap.add_argument("--score-thr", type=float, default=0.6, help="parents")
    ap.add_argument("--part-score-thr", type=float, default=0.35,
                    help="parts; lower is safe because containment filters false positives")
    ap.add_argument("--mask-thr", type=float, default=0.5)
    ap.add_argument("--containment", type=float, default=0.55,
                    help="min fraction of a part instance that must lie inside its parent")
    ap.add_argument("--name-strip-prefix", default="frame_",
                    help="prefix removed from the frame stem when naming masks. The packaged "
                         "exporter looks for 000000.png, not frame_000000.png, and silently "
                         "finds no labelled points if the names do not line up.")
    return ap.parse_args()


def _mask_name(img_path, strip_prefix: str) -> str:
    """The filename a frame's masks are written under."""
    stem = img_path.stem
    if strip_prefix and stem.startswith(strip_prefix):
        stem = stem[len(strip_prefix):]
    return f"{stem}.png"


def to_u8(m):
    return (np.asarray(m) > 0).astype(np.uint8) * 255


def cov_pct(m):
    return 100.0 * float((m > 0).mean()) if m.size else 0.0


def cast_inputs(inputs, model):
    dt = next(model.parameters()).dtype
    return {k: (v.to(dtype=dt) if torch.is_tensor(v) and v.is_floating_point() else v)
            for k, v in inputs.items()}


def instances(img, prompt, processor, model, device, score_thr, mask_thr):
    """Per-instance masks, so containment can be tested one instance at a time."""
    inputs = processor(images=img, text=prompt, return_tensors="pt").to(device)
    inputs = cast_inputs(inputs, model)
    with torch.no_grad():
        out = model(**inputs)
    res = processor.post_process_instance_segmentation(
        out, threshold=score_thr, mask_threshold=mask_thr,
            target_sizes=inputs["original_sizes"].tolist())[0]
    masks = res.get("masks", None)
    if masks is None or len(masks) == 0:
        return []
    arr = masks.detach().cpu().numpy()
    if arr.ndim == 2:
        arr = arr[None, ...]
    return [a > 0 for a in arr]


def union(masks, shape):
    acc = np.zeros(shape, dtype=bool)
    for m in masks:
        acc |= m
    return acc


def load_model(name: str, local_only: bool):
    """SAM3, from the cache when the hub refuses to answer.

    facebook/sam3 is a gated repo. The masks this calibration rests on were
    produced when the download still succeeded, so the weights are in the HF
    cache; what fails now is a metadata request for chat_template.json, a file
    newer transformers versions always look for and this model does not use.
    The request is made before the cache is consulted, takes a 401, and brings
    the whole run down after the frames have already been extracted.
    """
    kw = {"local_files_only": True} if local_only else {}
    try:
        proc = Sam3Processor.from_pretrained(name, **kw)
        mdl = Sam3Model.from_pretrained(name, **kw)
    except Exception as exc:
        if local_only:
            raise SystemExit(
                f"  modello non in cache: {exc}\n"
                f"  se non l'hai mai scaricato serve l'accesso al repo gated:\n"
                f"    huggingface-cli login   (dopo aver chiesto l'accesso su\n"
                f"    https://huggingface.co/facebook/sam3)")
        print(f"  hub non raggiungibile ({type(exc).__name__}), riprovo dalla cache",
              flush=True)
        proc = Sam3Processor.from_pretrained(name, local_files_only=True)
        mdl = Sam3Model.from_pretrained(name, local_files_only=True)
    return proc, mdl.to(DEVICE).eval()


def main():
    args = parse_args()
    processor, model = load_model(args.model, args.local_only)
    print(f"device={DEVICE} | parents thr={args.score_thr} | parts thr={args.part_score_thr} "
          f"| containment={args.containment}")

    imgs = sorted(Path(args.images).glob(args.glob))
    if args.limit:
        imgs = imgs[:args.limit]
    out = Path(args.out_dir)
    for c in OUT_CLASSES:
        (out / c).mkdir(parents=True, exist_ok=True)
    manifest = []

    if args.resume:
        # A run that dies partway - the gated-repo failure did exactly that -
        # otherwise costs its whole length again. A frame counts as done when
        # every output class already has its mask, so a partial frame is redone.
        done = {p.name for p in (out / OUT_CLASSES[0]).glob("*.png")}
        for c in OUT_CLASSES[1:]:
            done &= {p.name for p in (out / c).glob("*.png")}
        before = len(imgs)
        imgs = [p for p in imgs if _mask_name(p, args.name_strip_prefix) not in done]
        if before != len(imgs):
            print(f"  ripresa: {before - len(imgs)} fotogrammi gia' completi, "
                  f"{len(imgs)} da fare")

    for img_path in tqdm(imgs, desc="frames"):
        try:
            img = Image.open(img_path).convert("RGB")
        except Exception as exc:
            print(f"[WARN] {img_path.name}: {exc}")
            continue
        infer = img
        if args.max_side:
            w, h = img.size
            if max(w, h) > args.max_side:
                s = args.max_side / max(w, h)
                infer = img.resize((int(w * s), int(h * s)), Image.BILINEAR)
        W, H = infer.size
        shape = (H, W)

        # ---- 1. parents ------------------------------------------------
        parent_inst = {}
        for name, prompts in PARENT_PROMPTS.items():
            insts = []  # COMPLETED
            for p in prompts:
                insts += instances(infer, p, processor, model, DEVICE,  # COMPLETED
                                   args.score_thr, args.mask_thr)  # COMPLETED
            parent_inst[name] = insts  # COMPLETED
        parent_union = {n: union(v, shape) for n, v in parent_inst.items()}  # COMPLETED

        # ---- 2. parts, kept only inside their parent -------------------  # COMPLETED
        parts, stats = {}, {}  # COMPLETED
        for part, prompts in PART_PROMPTS.items():
            parent = parent_union[PART_PARENT[part]]  # COMPLETED
            kept, seen = [], 0  # COMPLETED
            for p in prompts:
                for inst in instances(infer, p, processor, model, DEVICE,  # COMPLETED
                                      args.part_score_thr, args.mask_thr):  # COMPLETED
                    seen += 1  # COMPLETED
                    area = int(inst.sum())  # COMPLETED
                    if area == 0:  # COMPLETED
                        continue  # COMPLETED
                    if (inst & parent).sum() / area < args.containment:
                        continue
                    kept.append(inst)
            m = union(kept, shape)
            # cap relative to the parent, not to the frame
            pa = int(parent.sum())
            if pa and m.sum() / pa > PART_MAX_FRACTION_OF_PARENT[part]:
                m = np.zeros(shape, dtype=bool)
            parts[part] = m
            stats[part] = {"instances_seen": seen, "instances_kept": len(kept),
                           "coverage_pct": round(cov_pct(m), 3)}

        # ---- 3. derived classes ---------------------------------------
        car = parent_union["car"]
        car_paint = car & ~(parts["car_glass"] | parts["car_tire"])
        building_wall = parent_union["building"] & ~parts["building_glass"]

        veg = union([i for p in STANDALONE_PROMPTS["vegetation"]
                     for i in instances(infer, p, processor, model, DEVICE,
                                        args.score_thr, args.mask_thr)], shape)
        road = union([i for p in STANDALONE_PROMPTS["asphalt"]
                      for i in instances(infer, p, processor, model, DEVICE,
                                         args.score_thr, args.mask_thr)], shape)
        if cov_pct(road) < ASPHALT_FALLBACK_MIN_COV_PCT:
            road |= union([i for p in ASPHALT_FALLBACK
                           for i in instances(infer, p, processor, model, DEVICE,
                                              args.score_thr, args.mask_thr)], shape)
        # vehicles and vegetation win over the road surface
        road = road & ~(car | veg)

        final = {"asphalt": road, "vegetation": veg,
                 "car": car, "car_paint": car_paint,
                 "car_glass": parts["car_glass"], "car_tire": parts["car_tire"],
                 "building": parent_union["building"],
                 "building_wall": building_wall, "building_glass": parts["building_glass"]}

        for cls, m in final.items():
            mu = to_u8(m)
            if args.max_side and (mu.shape[1], mu.shape[0]) != img.size:
                mu = np.array(Image.fromarray(mu).resize(img.size, Image.NEAREST))
            stem = img_path.stem
            if args.name_strip_prefix and stem.startswith(args.name_strip_prefix):
                stem = stem[len(args.name_strip_prefix):]
            Image.fromarray(mu).save(out / cls / f"{stem}.png")

        manifest.append({"frame": img_path.name,
                         "coverage_pct": {c: round(cov_pct(to_u8(m)), 3) for c, m in final.items()},
                         "part_stats": stats})

    (out / "manifest.json").write_text(json.dumps(manifest, indent=2))
    if manifest:
        print("\ncopertura media per classe (% del frame):")
        for c in OUT_CLASSES:
            vals = [m["coverage_pct"][c] for m in manifest if c in m["coverage_pct"]]
            if vals:
                print(f"  {c:<16} {sum(vals)/len(vals):6.2f}")
        print("\nparti: istanze viste -> tenute dopo il vincolo di contenimento")
        for p in PART_PROMPTS:
            seen = sum(m["part_stats"][p]["instances_seen"] for m in manifest)
            kept = sum(m["part_stats"][p]["instances_kept"] for m in manifest)
            print(f"  {p:<16} {seen:6d} -> {kept:6d}"
                  + (f"  ({100*kept/seen:.0f}% tenute)" if seen else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
