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
def refinement(exe):
    # A real incline and step must survive a common rotation. The only
    # transient that can disappear is the one observed through afterwards.
    with tempfile.TemporaryDirectory() as name:
        root = pathlib.Path(name)
        theta = np.deg2rad(.7)
        up = [np.sin(theta), 0., np.cos(theta)]
        with open(root/'poses.csv','w') as poses, open(root/'keyframes.bin','wb') as out, \
                open(root/'vertical.csv','w') as imu:
            poses.write('header\n')
            imu.write('header\n')
            for i in range(64):
                x = .5*i
                pos = [x,0.,.08*max(x-10.,0.)+.17*(x>20.)]
                ns = i*10**9
                poses.write(','.join(map(str,[ns,*pos,0,0,0,1,i,0,0,0,0,0,0,0,1]))+'\n')
                imu.write(','.join(map(str,[ns,*up,0.]))+'\n')
                cloud = [[x,0.,pos[2]-.5]]
                if i==0:
                    cloud.extend([[.42,0.,0.],[.42,1.,0.],[1.01,0.,0.],[-1.,0.,0.]])
                if i==1 or i==12:
                    cloud.append([1.01,0.,0.])
                if 5<=i<=10:
                    cloud.append([-1.8,0.,0.])
                np.asarray([len(cloud)],dtype='<u4').tofile(out)
                np.c_[cloud,np.ones(len(cloud))].astype('<f4').tofile(out)
        dst = root/'maps'
        subprocess.run([exe,str(root),str(dst),'--audit'],check=True)
        def summary(folder):
            return dict(line.split() for line in (folder/'summary.txt').read_text().splitlines())
        s = summary(dst)
        assert s['gravity_applied']=='1' and abs(float(s['gravity_tilt_deg'])-.7)<.001, s
        assert s['near_removed']=='1' and s['other_removed']=='1',s
        def cloud_xyz(name):
            buf = (dst/name).read_bytes().split(b'DATA binary\n')[1]
            return np.frombuffer(buf,dtype='<f4').reshape(-1,4)[:,:3]
        cleaned = cloud_xyz('bievr_loop.pcd')
        # In this fixture the world rotation is about Y, pivoting at zero.
        for x,y,keep in [(.42,0.,False),(.42,1.,True),(1.01,0.,True),(-1.,0.,False)]:
            point = [x*np.cos(theta),y,x*np.sin(theta)]
            assert (np.linalg.norm(cleaned-point,axis=1).min()<.001)==keep
        assert len(cloud_xyz('debody.pcd'))==len(cleaned)+1
        keys = np.loadtxt(dst/'keyposes.csv',delimiter=',',skiprows=1)
        assert keys[-1,12]>1. and np.max(np.diff(keys[:,12]))>.17
        np.testing.assert_allclose(np.linalg.norm(np.diff(keys[:,3:6],axis=0),axis=1),
                                   np.linalg.norm(np.diff(keys[:,10:13],axis=0),axis=1),atol=1.e-8)
        # Sparse orientation metadata must not induce a map rotation.
        log = root/'vertical.csv'
        log.write_text(''.join(log.read_text().splitlines(keepends=True)[:10]))
        fallback = root/'fallback'
        subprocess.run([exe,str(root),str(fallback),'--refine'],check=True)
        assert summary(fallback)['gravity_applied']=='0'
        assert not (fallback/'aligned.pcd').exists()
        print('rigid alignment and transient evidence ok')

if __name__=='__main__':
    refinement(sys.argv[1])
    for kind in ['corner','plane','storey']:
        test(sys.argv[1], kind)
