"""End-to-end checks for the standalone CPU worker. No ROS or GPU needed."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scan_planner/plan_manage/test"))
from stair_fixture import stair_cloud


def sample():
    cloud = stair_cloud()
    header = ("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(cloud)}\nHEIGHT 1\nPOINTS {len(cloud)}\nDATA binary\n")
    return header.encode() + cloud.tobytes()


# Upstream 35cd73f, Building, RTX 4060 Laptop, CuPy 14.2, with the same
# lowest-Z origin. Normalize NaNs and signed zero before hashing float16.
GPU = {
    "ground": "a2712a5ac4deb520562b5926e0135d5cb97af3d7d00c531a8b22eb751b3aed95",
    "ceiling": "942ae81c34cf70a38c1e2f58103b7cf2d850db0981f625cf8ac657fc5365978e",
    "grad_x": "4242f8fa1a4895b681cb7239686f32e046b7e54edd1e891689716e0a40d00a6d",
    "grad_y": "a6798491ecf7c4071f8795ca53a01cce0d2e87efc0337d89c84031771d65cd81",
    "cost": "c3166efb84449d10e01eda5133f0a6708bec5a729f3d1f0e417e4369d15a0244",
}


def run(pcd, *opts, reject=False):
    p = subprocess.run([sys.executable, str(ROOT/"pct/preprocess/build.py"), str(pcd), *opts],
                       text=True, capture_output=True, timeout=90)
    if reject:
        assert p.returncode != 0 and "PCT:" in p.stderr, p
        return
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


def test_upstream_parity_and_concurrent_build(tmp_path):
    pcd = tmp_path/"map with spaces.pcd"
    pcd.write_bytes(sample())
    run(pcd, "--check", reject=True)
    assert not (tmp_path/".pct-cache").exists()
    with ThreadPoolExecutor(2) as pool:
        first, second = pool.map(run, [pcd, pcd])
    assert first["path"] == second["path"]
    assert {first["status"], second["status"]} == {"built", "cached"}
    assert first["shape"] == [2, 80, 34]
    assert run(pcd, "--check")["status"] == "verified"
    with np.load(first["path"], allow_pickle=False) as result:
        for name, expected in GPU.items():
            data = result[name]
            assert data.dtype == "<f2"
            data[np.isnan(data)] = np.nan
            data[data == 0] = 0
            assert hashlib.sha256(data.tobytes()).hexdigest() == expected, name


def test_repair_and_exact_pcd_binding(tmp_path):
    pcd = tmp_path/"test.pcd"
    raw = sample()
    pcd.write_bytes(raw)
    dest = Path(run(pcd)["path"])
    dest.write_bytes(b"truncated")
    run(pcd, "--check", reject=True)
    assert dest.read_bytes() == b"truncated"
    assert run(pcd)["status"] == "rebuilt"
    pcd.write_bytes(raw[:-4] + np.float32(-.5).tobytes())
    run(pcd, "--check", reject=True)
    new = Path(run(pcd)["path"])
    assert new != dest
    new.write_bytes(dest.read_bytes())
    run(pcd, "--check", reject=True)
    pcd.write_bytes(raw)
    assert run(pcd)["status"] == "cached"


def test_bad_input_never_publishes(tmp_path):
    pcd = tmp_path/"invalid.pcd"
    raw = sample()
    for data in [raw[:-4], raw[:-4] + np.float32(np.nan).tobytes(),
                 raw[:-12] + np.array([3000, 3000, 500], "<f4").tobytes()]:
        pcd.write_bytes(data)
        run(pcd, reject=True)
    assert not list(tmp_path.rglob("*.npz"))
