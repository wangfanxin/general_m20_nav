#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""One offline CPU build per process. No ROS, motion commands or network calls."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import resource
import subprocess
import sys
import time
import zipfile

import numpy as np

import archive


HERE = Path(__file__).resolve().parent
SOURCE = HERE / "upstream/tomography"
REVISION = "35cd73fd82bcd51bc538429294af7646b2a09815"
SOURCES = {
    "config/scene.py": "8f33b2f091a6ff99756f47b1614259dfaf45a34bb2ae750e48e9b22af9a72b53",
    "config/scene_building.py": "2b4d407cf2f4cccb7b8b934ad9dc9faa769d790ba7be7a4d56e9c17d2794d07e",
    "scripts/kernels.py": "a3e9ba14964126406673b43c3151b642cf5498cd2ea223cf7f452c7a813bed3e",
    "scripts/tomogram.py": "d97a86da9aabd0bf6f87eeec2ea75ab3715f531af4cf9c874680090b1150e13e",
}


def identity(raw):
    # Only the pinned upstream templates may be compiled. The PCD supplies
    # numbers, never source text or compiler options.
    for name, expected in SOURCES.items():
        if hashlib.sha256((SOURCE/name).read_bytes()).hexdigest() != expected:
            raise ValueError("PCT upstream source mismatch: " + name)
    builder = hashlib.sha256()
    for filename in ("build.py", "cpu_backend.py", "archive.py"):
        builder.update((HERE/filename).read_bytes())
    return dict(format=archive.FORMAT, upstream=REVISION, builder=builder.hexdigest(),
                pcd_sha256=hashlib.sha256(raw).hexdigest())


def xyz(raw):
    """Read the same immutable bytes used for the cache key."""
    header, pos = {}, 0
    for _ in range(64):
        end = raw.find(b"\n", pos, pos+2048)
        if end < 0:
            raise ValueError("Invalid PCD header")
        row = raw[pos:end].decode("ascii").split()
        pos = end+1
        if row:
            header[row[0]] = row[1:]
        if row[:1] == ["DATA"]:
            break
    cols = header.get("FIELDS")
    if cols not in (["x", "y", "z"], ["x", "y", "z", "intensity"]):
        raise ValueError("Expected M20 XYZ or XYZI")
    n = len(cols)
    if (header.get("DATA") != ["binary"] or header.get("TYPE") != ["F"]*n
            or header.get("SIZE") != ["4"]*n or header.get("COUNT", ["1"]*n) != ["1"]*n):
        raise ValueError("Expected binary float32 PCD")
    count, = header.get("POINTS", [])
    if int(count) <= 0 or len(raw)-pos != int(count)*n*4:
        raise ValueError("PCD size does not match POINTS")
    pts = np.frombuffer(raw, "<f4", offset=pos).reshape(-1, n)[:, :3].copy()
    if not np.isfinite(pts).all() or np.abs(pts).max() > 10000:
        raise ValueError("Invalid PCD coordinates")
    return pts


def available_bytes():
    free = int(Path("/proc/meminfo").read_text().split("MemAvailable:")[1].split()[0])*1024
    cg = Path("/sys/fs/cgroup")
    for limit, used in [(cg/"memory.max", cg/"memory.current"),
                        (cg/"memory/memory.limit_in_bytes", cg/"memory/memory.usage_in_bytes")]:
        if limit.is_file() and used.is_file():
            cap = limit.read_text().strip()
            if cap.isdigit():
                free = min(free, int(cap)-int(used.read_text()))
    return free


def compute(points, key):
    # The worker exits after one map. Alias CuPy only here, never inside
    # the editor, the robot controller, or the static archive reader.
    import cpu_backend
    sys.modules["cupy"] = cpu_backend
    sys.path.insert(0, str(SOURCE/"scripts"))
    from tomogram import Tomogram
    from upstream.tomography.config.scene_building import SceneBuilding

    cfg = SceneBuilding()
    res, dh = cfg.map.resolution, cfg.map.slice_dh
    lo, hi = points.min(axis=0), points.max(axis=0)
    nx, ny = [int(np.ceil(v/res))+4 for v in (hi-lo)[:2]]
    nz = max(1, int(np.ceil((hi[2]-lo[2])/dh)))
    # Keep negative floors. Never silently change resolution or crop a layer.
    h0 = float(lo[2])+dh
    center = (hi[:2]+lo[:2])/2
    cells = nx*ny*nz
    # Six dense float32 fields plus differences, selections, exports and
    # scratch space. Keep headroom for the compiler and other processes.
    need = 100*cells + 3*points.nbytes + (512 << 20)
    if cells > 2**31-1 or need > available_bytes():
        raise ValueError(f"PCT volume {nx}x{ny}x{nz} exceeds memory or index budget "
                         f"(estimated {need >> 20} MiB including reserve)")
    tomo = Tomogram(cfg)
    tomo.initMappingEnv(center, nx, ny, nz, h0)
    cpu_backend.compile_host(tomo)
    *fields, _timing = tomo.point2map(points)
    valid = np.isfinite(fields[3])
    meta = dict(identity=key, center=center.tolist(), resolution=res, slice_h0=h0,
                slice_dh=dh, slices=nz, shape=list(fields[0].shape), points=len(points),
                measured=int(valid.sum()), scene="Building")
    return meta, fields


def build(pcd, directory, check):
    with pcd.open("rb") as src:
        size = os.fstat(src.fileno()).st_size
        if not 0 < size <= 128 << 20:
            raise ValueError("Expected a nonempty M20 PCD up to 128 MiB")
        raw = src.read(size)
    key = identity(raw)
    name = hashlib.sha256(json.dumps(key, sort_keys=True).encode()).hexdigest()
    dest = directory/(name+".npz")
    if check:
        return dest, archive.load(dest, key, metadata_only=True)[0], "verified"
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    # Only one dense build at a time in this map directory, even if
    # multiple clients request different maps concurrently.
    with (directory/".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        status = "built"
        if dest.is_file():
            try:
                meta, _ = archive.load(dest, key, metadata_only=True)
                return dest, meta, "cached"
            except (ValueError, KeyError, TypeError, EOFError, zipfile.BadZipFile):
                status = "rebuilt"
        meta, fields = compute(xyz(raw), key)
        archive.publish(dest, meta, fields)
        return dest, meta, status


def main():
    ap = argparse.ArgumentParser(description="Precompute the upstream PCT Building tomogram on CPU")
    ap.add_argument("pcd", type=Path)
    ap.add_argument("--cache-dir", type=Path, help="default: .pct-cache beside the PCD")
    ap.add_argument("--check", action="store_true", help="read-only verification, never build")
    args = ap.parse_args()
    start = time.monotonic()
    try:
        dest, meta, status = build(args.pcd, args.cache_dir or args.pcd.parent/".pct-cache", args.check)
    except (ValueError, OSError, MemoryError, KeyError, TypeError, EOFError,
            zipfile.BadZipFile, subprocess.SubprocessError) as exc:
        ap.exit(1, f"PCT: {exc}\n")
    print(json.dumps(dict(status=status, path=str(dest), **meta,
                          elapsed_s=round(time.monotonic()-start, 3),
                          main_peak_mib=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024, 1))))


if __name__ == "__main__":
    main()
