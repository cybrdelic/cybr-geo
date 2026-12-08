"""Isolated Intel OIDN filter; input and output are linear float32 RGBA arrays.

The qualified dependency is oidn==0.2.1 (Intel OIDN 1.4.3). Keep this in a
separate interpreter from Blender: the native runtimes must not be mixed.
"""
from __future__ import annotations

import argparse
import ctypes
import json
from pathlib import Path
import sys
import time

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--package-root", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=8)
    args = parser.parse_args()
    sys.path.insert(0, str(args.package_root.resolve()))
    import oidn

    if oidn.oidn_py_version != "0.2.1":
        raise RuntimeError(f"Unqualified OIDN binding: {oidn.oidn_py_version}")
    rgba = np.load(args.input, allow_pickle=False)
    if rgba.ndim != 3 or rgba.shape[-1] != 4 or rgba.dtype != np.float32:
        raise ValueError("Expected float32 H×W×4 RGBA buffer")
    if not np.isfinite(rgba).all():
        raise ValueError("Nonfinite radiance cannot be denoised")
    color = np.ascontiguousarray(rgba[:, :, :3])
    result = np.empty_like(color)
    height, width = color.shape[:2]
    library = args.package_root / "oidn/lib.linux.x64/libOpenImageDenoise.so.1.4.3"
    lib = ctypes.CDLL(str(library))
    lib.oidnSetDevice1i.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    lib.oidnSetDevice1i.restype = None
    lib.oidnSetFilter1b.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_bool]
    lib.oidnSetFilter1b.restype = None
    started = time.perf_counter()
    device = oidn.NewDevice(oidn.DEVICE_TYPE_CPU)
    lib.oidnSetDevice1i(device, b"numThreads", args.threads)
    oidn.CommitDevice(device)
    filt = oidn.NewFilter(device, "RT")
    oidn.SetSharedFilterImage(filt, "color", color, oidn.FORMAT_FLOAT3, width, height)
    oidn.SetSharedFilterImage(filt, "output", result, oidn.FORMAT_FLOAT3, width, height)
    lib.oidnSetFilter1b(filt, b"hdr", True)
    oidn.CommitFilter(filt)
    oidn.ExecuteFilter(filt)
    error = oidn.GetDeviceError(device)
    elapsed = time.perf_counter() - started
    oidn.ReleaseFilter(filt)
    oidn.ReleaseDevice(device)
    if error or not np.isfinite(result).all():
        raise RuntimeError(f"OIDN failure: {error}")
    rgba[:, :, :3] = result
    np.save(args.output, rgba, allow_pickle=False)
    receipt = {
        "denoiser": "Intel Open Image Denoise",
        "version": oidn.oidn_version,
        "binding_version": oidn.oidn_py_version,
        "filter": "RT",
        "input_space": "scene-linear HDR",
        "auxiliary_passes": False,
        "threads": args.threads,
        "device_error": error,
        "filter_seconds": elapsed,
        "resolution": [width, height],
        "process_isolated": True,
    }
    args.output.with_suffix(".json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(json.dumps(receipt), flush=True)


if __name__ == "__main__":
    main()
