#!/usr/bin/env python3
"""Camera focal length from Depth Anything 3's own camera estimate.

  calibrate.py frame1.jpg frame2.jpg ...   prints the estimated horizontal field of view per picture

The any-view model (DA3-LARGE-1.1) predicts the intrinsics of each picture along with its depth. The
mapper needs the focal length to turn the metric model's output into metres; write the result to
camera.json next to this file with --write.
"""
import argparse, json, math, pathlib

import numpy as np
import torch
from PIL import Image
from depth_anything_3.api import DepthAnything3

ap = argparse.ArgumentParser()
ap.add_argument("images", nargs="+")
ap.add_argument("--write", action="store_true", help="save the median to camera.json")
a = ap.parse_args()

dev = "mps" if torch.backends.mps.is_available() else "cpu"
model = DepthAnything3.from_pretrained("depth-anything/DA3-LARGE-1.1").to(dev).eval()
with torch.no_grad():
    pred = model.inference([np.asarray(Image.open(p).convert("RGB")) for p in a.images], process_res=504)
w = pred.depth.shape[2]
fovs = []
for p, k in zip(a.images, pred.intrinsics):
    fov = 2 * math.degrees(math.atan((w / 2) / k[0, 0]))
    fovs.append(fov)
    print(f"{p}: fx {k[0, 0]:.1f} fy {k[1, 1]:.1f} cx {k[0, 2]:.1f} cy {k[1, 2]:.1f} of {w} px wide -> {fov:.1f} deg across")
med = float(np.median(fovs))
print(f"median {med:.1f} deg across")
if a.write:
    out = pathlib.Path(__file__).with_name("camera.json")
    out.write_text(json.dumps({"hfov_deg": round(med, 1), "source": "DA3-LARGE-1.1 intrinsics", "pictures": len(fovs)}, indent=2) + "\n")
    print("wrote", out)
