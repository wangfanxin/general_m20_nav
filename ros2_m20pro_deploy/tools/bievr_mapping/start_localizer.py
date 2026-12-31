#!/usr/bin/env python3
"""Validate the selected prior and start only the BIEVR odometry node."""
import hashlib
import json
import os
from pathlib import Path
import sys


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def verify(root, pcd):
    meta = json.loads(pcd.with_suffix('.localization.json').read_text())
    if (meta.get('backend') != 'bievr-gravity-v1' or
            meta.get('pcd_sha256') != digest(pcd) or
            meta.get('profile_sha256') != digest(root/'mapper/m20.yaml')):
        raise ValueError('定位地图或传感器参数与建图时不一致，已停止启动。')
    if not os.access(root/'bievr_localize', os.X_OK):
        raise RuntimeError('缺少 BIEVR 定位程序，请先构建。')


def main(args):
    root = Path(__file__).resolve().parent.parent
    if len(args) == 2 and args[0] == '--verify':
        verify(root, Path(args[1]).absolute())
        return
    if len(args) != 4:
        raise ValueError('expected PCD INIT_POSE LIDAR_TOPIC IMU_TOPIC')
    pcd = Path(args[0]).absolute()
    verify(root, pcd)
    lib = root/'dep/usr/lib/aarch64-linux-gnu'
    os.environ['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None, (
        str(lib), str(lib/'atlas'), os.environ.get('LD_LIBRARY_PATH'))))
    os.chdir(root)
    print('BIEVR verified prior', pcd, flush=True)
    os.execv(str(root/'bievr_localize'), ['bievr_localize','--live',str(pcd),args[1],'3',
             '--ros-args','-r','/LIDAR/POINTS:='+args[2],'-r','/m20/imu:='+args[3]])


if __name__ == '__main__':
    main(sys.argv[1:])
