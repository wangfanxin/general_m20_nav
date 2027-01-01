#!/usr/bin/env python3
"""Validate the selected prior and start only the BIEVR odometry node."""
import hashlib
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
import urllib.request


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


def standby(instance, maps=Path('/ws/data/maps')):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open('http://127.0.0.1:8088/api/state',timeout=2) as response:
        state = json.load(response)
    live = state.get('live') or {}
    bridge = live.get('bridge_status') or {}
    if (not live.get('bridge_alive') or not instance or instance != bridge.get('chassis_id')
            or bridge.get('dryrun') is not False or bridge.get('chassis_claimed') is not False
            or bridge.get('control_session')
            or not bridge.get('stationary')):
        raise RuntimeError('请先交还底盘并停稳。')
    pcd = Path(state['pcd_path']).resolve(strict=True)
    if pcd.parent != maps or pcd.suffix != '.pcd':
        raise ValueError('未确认当前地图。')
    pose = (live.get('robot_pose') if live.get('odom_alive') and
            not live.get('pose_diverged') and not live.get('odom_drifting') else None)
    seed = '0,0,0,0,0,0'
    if pose and all(math.isfinite(pose[k]) for k in ('x','y','z','yaw')):
        seed = ','.join(map(str,(pose['x'],pose['y'],pose['z'],0,0,math.degrees(pose['yaw']))))
    return pcd,seed


def restart(root,instance):
    """Replace only the live BIEVR node. Leave the planner and editor running."""
    with open('/run/m20-loc-restart.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        pcd,seed = standby(instance)
        verify(root,pcd)
        old = []
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                args=(proc/'cmdline').read_bytes().split(b'\0')
                if args[:2] != [b'bievr_localize',b'--live']:
                    continue
                if (len(args) < 3 or (proc/'exe').resolve(strict=True) != (root/'bievr_localize').resolve()
                        or args[2] != os.fsencode(pcd)):
                    raise RuntimeError('存在其他定位任务。')
                old.append(proc)
            except (FileNotFoundError,ProcessLookupError):
                continue
        if len(old)>1:
            raise RuntimeError('存在多个定位进程。')
        if old:
            proc = old[0]
            fd = os.pidfd_open(int(proc.name))
            try:
                # Verify again with the pidfd held so PID reuse cannot target a different process.
                if ((proc/'exe').resolve(strict=True) != (root/'bievr_localize').resolve()
                        or (proc/'cmdline').read_bytes().split(b'\0')[:3] !=
                        [b'bievr_localize', b'--live', os.fsencode(pcd)]):
                    raise RuntimeError('定位进程发生变化。')
                if standby(instance)[0] != pcd:
                    raise RuntimeError('地图变更。')
                signal.pidfd_send_signal(fd,signal.SIGTERM)
                if not select.select([fd],[],[],5)[0]:
                    raise RuntimeError('未确认旧定位进程退出。')
            finally:
                os.close(fd)
        if standby(instance)[0] != pcd:
            raise RuntimeError('地图变更。')
        with open('/ws/data/logs/localizer_restart.log','ab') as log:
            child=subprocess.Popen([sys.executable,'deploy/gos/m20_cpu.py',sys.executable,
                str(Path(__file__).resolve()),str(pcd),seed,'/LIDAR/POINTS','/m20/imu'],
                stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
            time.sleep(1.)
            if child.poll() is not None:
                raise RuntimeError('定位进程启动失败。')


def main(args):
    root = Path(__file__).resolve().parent.parent
    if len(args) == 2 and args[0]=='--restart':
        restart(root,args[1])
        return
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
