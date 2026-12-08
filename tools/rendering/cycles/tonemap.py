"""Apply the recorded Blender view transform to isolated filtered HDR radiance.

No product geometry is loaded and no new light transport is performed. The
filtered signal must match the original retained Cycles EXR dimensions.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
from time import perf_counter

import bpy
import numpy as np


def sha(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--shot", required=True)
    parser.add_argument("--raw-exr", type=Path, required=True)
    parser.add_argument("--filtered", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--receipt", type=Path, required=True)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    started = perf_counter()
    manifest = json.loads(args.scene.read_text())
    shot = manifest["shots"][args.shot]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = float(shot.get("camera", {}).get("exposure", shot.get("exposure", 0.)))
    scene.view_settings.gamma = 1.
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.color_mode = "RGBA"
    raw = bpy.data.images.load(str(args.raw_exr), check_existing=False)
    width, height = raw.size
    rgba = np.load(args.filtered, allow_pickle=False)
    if rgba.shape != (height, width, 4) or rgba.dtype != np.float32 or not np.isfinite(rgba).all():
        raise ValueError("Filtered radiance does not match the retained original EXR")
    filtered = bpy.data.images.new("Filtered actual Cycles radiance", width=width,
                                   height=height, alpha=True, float_buffer=True)
    filtered.colorspace_settings.name = raw.colorspace_settings.name
    filtered.pixels.foreach_set(rgba.ravel())
    filtered.update()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    filtered.save_render(str(args.output), scene=scene)
    receipt = {
        "stage": "minimal Blender colour conversion after isolated OIDN",
        "new_geometry_or_path_tracing": False,
        "seconds_in_blender": perf_counter() - started,
        "blender_version": bpy.app.version_string,
        "source_manifest_sha256": sha(args.scene),
        "shot": args.shot,
        "resolution": [width, height],
        "input_colorspace": raw.colorspace_settings.name,
        "view_transform": scene.view_settings.view_transform,
        "look": scene.view_settings.look,
        "exposure": scene.view_settings.exposure,
        "gamma": scene.view_settings.gamma,
        "raw_exr_sha256": sha(args.raw_exr),
        "filtered_radiance_sha256": sha(args.filtered),
        "output_png_sha256": sha(args.output),
    }
    args.receipt.write_text(json.dumps(receipt, indent=2) + "\n")
    print(json.dumps(receipt), flush=True)


if __name__ == "__main__":
    main()
