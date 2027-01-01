# SPDX-License-Identifier: GPL-2.0-or-later
"""Static PCT arrays. This reader needs neither CuPy nor the compiler."""
import json
import os
from pathlib import Path
import tempfile
import zipfile

import numpy as np


FIELDS = ("cost", "grad_x", "grad_y", "ground", "ceiling")
FORMAT = "m20-pct-building-v1"


def load(path, identity, *, metadata_only=False):
    """Check provenance and read every array (including its ZIP CRC).

    Match the upstream export precision. Preserve the NaN unknown cells,
    since a low cost alone is not evidence of a usable surface.
    """
    with zipfile.ZipFile(path) as z:
        expected = {name + ".npy" for name in (*FIELDS, "metadata")}
        if (len(z.infolist()) != len(expected) or set(z.namelist()) != expected
                or any(m.compress_type != zipfile.ZIP_STORED for m in z.infolist())
                or z.getinfo("metadata.npy").file_size > 16384):
            raise ValueError("Invalid PCT archive")
        with np.load(path, allow_pickle=False) as src:
            meta = json.loads(src["metadata"].tobytes())
            if not isinstance(meta, dict) or meta.get("identity") != identity:
                raise ValueError("Map or PCT version mismatch")
            n, x, y = meta["shape"]
            if (not all(type(i) is int and i > 0 for i in (n, x, y))
                    or n > meta["slices"] or n*x*y > 2**31-1):
                raise ValueError("Invalid PCT dimensions")
            arrays = {}
            for field in FIELDS:
                if not 2*n*x*y < z.getinfo(field+".npy").file_size <= 2*n*x*y+512:
                    raise ValueError("Invalid PCT field length")
                a = src[field]
                if a.dtype != np.dtype("<f2") or a.shape != (n, x, y):
                    raise ValueError("Invalid PCT field " + field)
                if np.isinf(a).any() or (field in FIELDS[:3] and np.isnan(a).any()):
                    raise ValueError("Invalid values in PCT field " + field)
                if not metadata_only:
                    arrays[field] = a
            return meta, arrays


def publish(path, meta, fields):
    """Validate the complete file before exposing it to readers."""
    with tempfile.TemporaryDirectory(dir=path.parent) as td:
        tmp = Path(td)/"map.npz"
        with tmp.open("wb") as out:
            metadata = np.frombuffer(json.dumps(meta, allow_nan=False).encode(), dtype="u1")
            np.savez(out, metadata=metadata,
                     **{k: a.astype("<f2") for k, a in zip(FIELDS, fields)})
            out.flush()
            os.fsync(out.fileno())
        load(tmp, meta["identity"], metadata_only=True)
        os.replace(tmp, path)
