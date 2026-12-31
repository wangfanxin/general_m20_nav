#!/usr/bin/env python3
"""Exercise the actual graph binary against a known revisit and two false ones."""
import csv
import pathlib
import subprocess
import sys
import tempfile
import numpy as np

def scene(root, kind):
    rng = np.random.default_rng(803)
    # Mock a long detour with two observations of the same corner at the ends.
    walls = []
    for axis, val in [(0, 3.), (2, -.5), (1, -2.), (0, -1.4)]:
        p = rng.uniform([-2., -2., -.5], [3., 3., 2.5], size=(6400, 3))
        p[:, axis] = val
        walls.append(p)
    pts = np.vstack(walls) if kind != "plane" else walls[1]
    delta = np.array([.16, -.11, .07 if kind != "storey" else 4.])
    shift = np.array([.6, .1, 0.])
    angles = np.arange(61) * 2*np.pi/60
    with open(root/'poses.csv', 'w') as txt, open(root/'keyframes.bin', 'wb') as out:
        txt.write("test\n")
        for i, angle in enumerate(angles):
            pos = np.array([6 * np.sin(angle), 6 * (1-np.cos(angle)), 0.])
            pos += (shift+delta)*i/60
            txt.write(','.join(map(str, [i*10**9, *pos, 0, 0, 0, 1, i, 0, 0, 0, 0, 0, 0, 0, 1]))+'\n')
            if i<4 or i>56:
                cloud = pts+(delta if i>56 else 0.)
            else:
                cloud = np.array([pos])
            np.array([len(cloud)],dtype='<u4').tofile(out)
            np.c_[cloud, np.ones(len(cloud))].astype('<f4').tofile(out)

def test(exe, kind):
    with tempfile.TemporaryDirectory() as name:
        root = pathlib.Path(name)
        scene(root,kind)
        dst = root/'maps'
        subprocess.run([exe,str(root),str(dst),'--compare-range','2'],check=True)
        full = (dst/'bievr_loop.pcd').read_bytes()
        near = (dst/'range_comparison.pcd').read_bytes()
        assert 0 < len(near.split(b'DATA binary\n')[1]) < len(full.split(b'DATA binary\n')[1])
        if kind == 'corner':
            control = root/'control'
            subprocess.run([exe,str(root),str(control)],check=True)
            assert not (control/'range_comparison.pcd').exists()
            for name in ['bievr_loop.pcd','loops.csv','keyposes.csv']:
                assert (dst/name).read_bytes() == (control/name).read_bytes()
        with open(dst/'loops.csv') as f:
            accepted = [r for r in csv.DictReader(f) if int(r['used'])]
        if kind == 'corner':
            assert accepted, 'did not recover the revisit'
            keys = np.genfromtxt(dst/'keyposes.csv',names=True,delimiter=',')
            err = np.linalg.norm([keys['ox'][-1]-.6, keys['oy'][-1]-.1, keys['oz'][-1]])
            assert err<.07, err
        else:
            assert not accepted
            assert (dst/'bievr.pcd').read_bytes()==(dst/'bievr_loop.pcd').read_bytes()
        print(kind, 'ok')
if __name__=='__main__':
    for kind in ['corner','plane','storey']:
        test(sys.argv[1], kind)
