#!/usr/bin/env python3
"""One on-demand BIEVR mapping worker. All commands have a fixed scope on this GOS."""
import base64
import csv
import fcntl
import hashlib
import json
import os
import re
import secrets
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT.parent / 'data'
WEB = ROOT / 'web'
MAPS = DATA / 'maps'
BAGS = DATA / 'bags'
STATE = WEB / 'current.json'
UNIT = 'm20-bievr-record'
IMAGE = 'm20-scan-planner:humble-arm64'
ACTIVE = ('starting', 'recording', 'closing', 'rebuilding', 'checking')
NAME = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,79}')
GIB = 1024**3


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def read(path):
    if not path.is_file():
        return {}
    return json.loads(path.read_text())


def store(v, **updates):
    v.update(updates)
    temp = STATE.with_suffix('.tmp')
    temp.write_text(json.dumps(v, ensure_ascii=False))
    temp.replace(STATE)


def summary(path):
    return {k: float(v) for k, v in (line.split() for line in path.read_text().splitlines())}


def jobdir(v):
    return WEB / v['id']


def running():
    return subprocess.run(['systemctl', 'is-active', '--quiet', UNIT],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0


def status():
    s = read(STATE) or dict(phase='idle')
    s.update(free_gib=round(shutil.disk_usage(DATA).free / GIB, 2), engine='bievr-4dof',
             available=all((ROOT / x).is_file() for x in
                           ('mapper_front','mapper_live','mapper_graph','mapper/capture.py','mapper/gos.sh',
                            'mapper/cyclonedds_m20.xml')))
    if 'id' in s:
        directory = jobdir(s)
        stats = read(directory / 'sensors.json')
        s.update(stats)
        live = directory / 'live' / 'preview.json'
        if live.is_file():
            s['preview'] = read(live)
            s['preview']['age'] = round(max(0., time.time() - live.stat().st_mtime), 2)
        if s['phase'] in ('starting', 'recording'):
            if (directory / 'stop').exists():
                s['phase'] = 'closing'
            elif stats:
                if time.time() - (directory/'sensors.json').stat().st_mtime > 5:
                    s['ready'] = False
                s['phase'] = 'recording'
        if s['phase'] in ACTIVE and time.time() - STATE.stat().st_mtime > 12 and not running():
            s.update(phase='error', error='机载任务已中断，检查已保存的录包后重建。')
        if s['phase'] == 'rebuilding' and s.get('from_live'):
            s['optimizing'] = True
        elif s['phase'] == 'rebuilding':
            log = directory / 'mapping.log'
            if log.is_file():
                with log.open('rb') as f:
                    f.seek(max(0, log.stat().st_size - 3000))
                    lines = f.read().decode(errors='replace')
                windows = re.findall(r'windows=(\d+)', lines)
                if windows:
                    s['windows'] = int(windows[-1])
                s['optimizing'] = 'done: packets=' in lines
    s['bags'] = [p.name for p in sorted(BAGS.iterdir(), key=lambda p:p.stat().st_mtime, reverse=True)
                 if re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,127}', p.name)
                 and not p.is_symlink() and (p/'metadata.yaml').is_file()
                 and '/LIDAR/POINTS' in (p/'metadata.yaml').read_text(errors='ignore')
                 and '/m20/imu' in (p/'metadata.yaml').read_text(errors='ignore')
                 and len(list(p.glob('*.db3'))) == 1]
    return s


def target(name):
    check(NAME.fullmatch(name), '名称只能包含英文、数字、点、下划线或连字符。')
    dst = MAPS / (name + '.pcd')
    check(not os.path.lexists(dst) and not os.path.lexists(dst.with_suffix('.localization.json'))
          and not os.path.lexists(dst.with_suffix('.bievr.json'))
          and not (DATA/'routes'/(name+'.stairwell_zones.json')).exists(),
          '已有同名地图或楼梯标定，请换一个名字。')
    return dst


def require_idle():
    # Read-only interlock. Never stop navigation, factory motion or an existing recorder.
    unsafe = {'scan_planner_no', 'scan_planner_nod', 'relocation_node', 'super_lio_node',
              'mapper_front', 'mapper_live', 'mapper_graph', 'bievr_localize'}
    for p in Path('/proc').glob('[0-9]*'):
        try:
            comm = (p/'comm').read_text().strip()
            argv = (p/'cmdline').read_bytes().replace(b'\0', b' ')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        check(comm not in unsafe and not (comm.startswith('python') and
              (b'ros2 bag record' in argv or b'twist_to_nav_cmd_bridge.py' in argv or
               b'step1_navigation.launch.py' in argv or b'/mapper/capture.py' in argv)),
              '已有导航、建图或录包进程，请先在原控制台结束任务。')


def begin(name, existing='', keep_bag=True):
    s = status()
    check(s['available'], '机载 BIEVR 组件不完整。')
    check(s['phase'] not in ACTIVE and not running(), '机上已有任务。')
    check(s['free_gib'] >= (2 if existing else 4), '机载可用空间不足。')
    target(name)
    require_idle()
    token = secrets.token_hex(8)
    if existing:
        check(existing in s['bags'], '未找到含雷达和 IMU 的完整录包。')
    bag = existing or ('web_' + name + '_' + token)
    v = dict(id=token, name=name, bag=bag, replay=bool(existing), keep_bag=keep_bag or bool(existing), started=int(time.time()),
             phase='starting' if not existing else 'rebuilding')
    d = jobdir(v)
    d.mkdir()
    os.chown(d, ROOT.stat().st_uid, ROOT.stat().st_gid)
    store(v)
    try:
        subprocess.run(['systemd-run','--quiet','--collect','--unit='+UNIT,
                        '/usr/bin/python3',str(Path(__file__).resolve()),'worker',token],
                       check=True, timeout=12)
    except Exception:
        store(v,phase='error',error='机载后台任务未能启动。')
        raise
    return status()


def stop(token):
    v = read(STATE)
    check(v.get('id') == token and v.get('phase') == 'starting' and running(),
          '任务已变更，刷新状态后再试。')
    (jobdir(v)/'stop').touch()
    return status()


def record(v):
    d = jobdir(v)
    # Only the new job and raw bag directory are writable inside this container.
    cmd = ['docker','run','--rm','--name','m20-bievr-capture','--network','host','--ipc','host',
           '--user',f'{ROOT.stat().st_uid}:{ROOT.stat().st_gid}','--cpuset-cpus','0-6',
           '-e','HOME=/tmp','-e','ROS_DOMAIN_ID=0','-e','RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
           '-e','CYCLONEDDS_URI=file:///mapper/cyclonedds_m20.xml',
           '-e','M20_GOS_DDS_IP=10.21.31.104','-e','JOB_ID='+v['id'],'-e','BAG_NAME='+v['bag'],
           '-v',f'{ROOT}/mapper:/mapper:ro','-v',f'{BAGS}:/bags','-v',f'{d}:/job',
           '-v',f'{ROOT}/mapper:/eval/mapper:ro','-v',f'{ROOT}/mapper_live:/eval/mapper_live:ro',
           '-v',f'{ROOT}/dep:/eval/dep:ro','-v',f'{ROOT}/BIEVR-LIO/config:/eval/BIEVR-LIO/config:ro',
           IMAGE, 'bash','-ec','source /opt/ros/humble/setup.bash; exec python3 /mapper/capture.py']
    with (d/'capture.log').open('wb') as f:
        rc = subprocess.call(cmd,stdout=f,stderr=subprocess.STDOUT)
    check(rc == 0 and (BAGS/v['bag']/'metadata.yaml').is_file(),
          '录包未正常完成，请检查传感器和 capture.log。已采集的文件会保留。')


def validate(path):
    with path.open('rb') as f:
        header = {}
        for _ in range(20):
            line = f.readline(512).decode('ascii').strip().split()
            if line:
                header[line[0]] = line[1:]
                if line[0]=='DATA':
                    break
        n = int(header['POINTS'][0])
        check(header['DATA']==['binary'] and header['FIELDS']==['x','y','z','intensity']
              and n>=5000 and f.tell()+n*16 == path.stat().st_size, 'PCD 格式或点数校验失败。')
        lo, hi = float('inf'), -float('inf')
        for x,y,z,intensity in struct.iter_unpack('<ffff', f.read()):
            check(all(abs(v)<1e7 for v in (x,y,z,intensity)), 'PCD 中有非有限坐标。')
            lo, hi = min(lo,z),max(hi,z)
        check(hi-lo>=1, '地图高度跨度不足。')
    return n


def publish(src, dst, token):
    """Commit the PCD last. Both readers see the same calibrated prior and track."""
    from start_localizer import digest
    with (src.parent/'keyposes.csv').open() as f:
        xyz = [[round(float(row[k]), 4) for k in ('ox','oy','oz')] for row in csv.DictReader(f)]
    check(len(xyz) >= 3, '有效轨迹过短。')
    sha = digest(src)
    created = []
    try:
        for suffix, obj in (
                ('.bievr.json', dict(id=token, sha256=sha, xyz=xyz)),
                ('.localization.json', dict(backend='bievr-gravity-v1', pcd_sha256=sha,
                                             profile_sha256=digest(ROOT/'mapper/m20.yaml')))):
            path = dst.with_suffix(suffix)
            with path.open('x') as f:
                created.append(path)
                json.dump(obj, f, allow_nan=False)
        os.link(src, dst)
    except Exception:
        for path in created:
            path.unlink()
        raise


def rebuild(v):
    name = 'web_'+v['id']
    live = jobdir(v)/'live'
    completed = read(jobdir(v)/'live.complete')
    use_live = False
    if completed and (live/'stats.txt').is_file() and not v['replay']:
        st = summary(live/'stats.txt')
        use_live = (st['packets'] == completed['lidar'] and
                    st['imu'] + st['imu_duplicate'] == completed['imu'] and
                    st['selected'] == st['submitted'] and not st['missing_output'])
    store(v,phase='rebuilding',from_live=use_live)
    require_idle()
    task = ['finish',v['id']] if use_live else ['replay',v['bag'],name,'1']
    with (jobdir(v)/'mapping.log').open('wb') as f:
        rc = subprocess.call(['bash',str(ROOT/'mapper/gos.sh'),*task],
                             env=dict(os.environ, M20_BAG_ROOT=str(BAGS)),
                             stdout=f,stderr=subprocess.STDOUT)
    check(rc==0,'BIEVR 重建失败，原始录包已保留。请检查 mapping.log。')
    store(v,phase='checking')
    result = ROOT/'results'/(name+'_map')
    stats = summary((live if use_live else ROOT/'results'/name)/'stats.txt')
    graph = summary(result/'summary.txt')
    check(stats['selected']==stats['submitted'] and stats['missing_output']==0 and graph['dof']==4,
          '时间重组或回环配置校验失败。')
    src = result/'bievr_loop.pcd'
    n = validate(src)
    dst = target(v['name'])
    check(stats.get('tilt_weight', 0.) > 0. and 'gravity_applied' in graph
          and 'near_removed' in graph and 'other_removed' in graph,
          '建图版本或重力约束不匹配，未发布地图。请检查 mapper_front 和 mapper_graph。')
    publish(src, dst, v['id'])
    warnings = []
    if not v.get('keep_bag', True) and not v.get('replay'):
        try:
            remove_bag(v['bag'])
        except (OSError, RuntimeError):
            warnings.append('地图已保存，但原始包未完全清理，请查看文件列表')
    for k, desc in [('window_gaps','时间窗缺口'), ('one_ring_group','仅一组雷达线束的窗口'),
                    ('imu_gaps_gt25ms','IMU 间隔超过 25 ms')]:
        if stats[k]:
            warnings.append(f'{desc} {int(stats[k])} 处')
    warning = '，'.join(warnings) + '。使用前请核对点云。' if warnings else ''
    store(v,phase='done',file=dst.name,points=n,loops=int(graph['loops']),windows=int(stats['windows']),
          warning=warning, gravity_applied=bool(graph['gravity_applied']),
          gravity_blocks=int(graph['gravity_blocks']), gravity_tilt_deg=graph['gravity_tilt_deg'],
          near_removed=int(graph['near_removed']), other_removed=int(graph['other_removed']))


def worker(token):
    v = read(STATE)
    check(v['id']==token and v['phase'] in ('starting','rebuilding'), '任务已变更。')
    try:
        if not v['replay']:
            record(v)
        rebuild(v)
    except Exception as e:
        store(v,phase='error',error=str(e)[:250])
        raise


def preview(token, offset, pose):
    s = status()
    check(token == s.get('id') and len(token) == 16, '机载任务已变更，请刷新。')
    meta = s.get('preview')
    if not meta:
        return s
    base = jobdir(s)/'live'
    def part(file, first, end, width, limit):
        check(0 <= first <= end, '预览进度失效，请重新连接。')
        with (base/file).open('rb') as f:
            f.seek(first*width)
            data = f.read(min(limit, end-first)*width)
        check(len(data) == min(limit, end-first)*width, '预览正在更新。')
        return base64.b64encode(data).decode('ascii')
    s['cloud'] = part('cloud.bin', offset, meta['voxels'], 8, 60000)
    s['trail'] = part('trail.bin', pose, meta['poses'], 16, 10000)
    s['recent'] = base64.b64encode((base/'recent.bin').read_bytes()).decode('ascii')
    return s


def saved_web_maps():
    """Only expose finalized maps linked into data/maps by rebuild()."""
    published = {}
    for path in MAPS.glob('*.pcd'):
        if not path.is_symlink() and path.is_file() and NAME.fullmatch(path.stem):
            st = path.stat()
            published[(st.st_dev, st.st_ino)] = path.stem
    for folder in (ROOT/'results').glob('web_*_map'):
        found = re.fullmatch(r'web_([0-9a-f]{16})_map', folder.name)
        path = folder/'bievr_loop.pcd'
        if not found or folder.is_symlink() or path.is_symlink() or not path.is_file():
            continue
        st = path.stat()
        name = published.get((st.st_dev, st.st_ino))
        if name:
            yield found[1], name, path


def web_bags():
    for p in BAGS.glob('web_*'):
        if (not p.is_symlink() and p.is_dir() and
                re.fullmatch(r'web_[A-Za-z0-9_][A-Za-z0-9_.-]{0,79}_[0-9a-f]{16}', p.name)):
            files = list(p.iterdir())
            if (any(f.name == 'metadata.yaml' for f in files) and any(f.suffix == '.db3' for f in files)
                    and all(f.is_file() and not f.is_symlink() and
                            (f.name == 'metadata.yaml' or f.suffix == '.db3') for f in files)):
                yield p, files


def remove_bag(name):
    for path, files in web_bags():
        if path.name == name:
            for f in files:
                f.unlink()
            path.rmdir()
            return
    raise RuntimeError('该包不属于完整的网页录制任务，未清理。')


def cleanup(kind, key, sha):
    check(not running() and read(STATE).get('phase') not in ACTIVE, '录制或建图中不能清理。')
    require_idle()
    if kind == 'bag':
        remove_bag(key)
    else:
        check(kind == 'map', '不支持的操作')
        from start_localizer import digest
        saved = list(saved_web_maps())
        match = next(((name, path) for token,name,path in saved if token == key), None)
        check(match is not None and len(saved)>1, '请至少保留一张已发布地图。')
        name, src = match
        dst = MAPS/(name+'.pcd')
        check(dst.samefile(src) and digest(src) == sha, '地图已变化，请重新同步。')
        for suffix in ('.localization.json', '.bievr.json'):
            path = dst.with_suffix(suffix)
            if path.exists():
                check(not path.is_symlink() and read(path).get('pcd_sha256' if suffix=='.localization.json'
                                                           else 'sha256') == sha, '地图附属文件不匹配。')
        dst.unlink()
        for suffix in ('.localization.json', '.bievr.json'):
            dst.with_suffix(suffix).unlink(missing_ok=True)
        src.unlink()
        if read(STATE).get('id') == key:
            store(dict(phase='idle'))
    return status()


def catalog():
    maps = []
    for token, name, path in saved_web_maps():
        digest = hashlib.sha256()
        with path.open('rb') as f:
            header = f.read(1024).partition(b'DATA binary\n')[0]
            points = re.search(rb'(?m)^POINTS (\d+)$', header)
            if not points:
                continue
            f.seek(0)
            for chunk in iter(lambda: f.read(1024*1024), b''):
                digest.update(chunk)
        item = dict(id=token, name=name, points=int(points[1]), sha256=digest.hexdigest(),
                    size=path.stat().st_size, time=int(path.stat().st_mtime))
        marker = MAPS/(name+'.localization.json')
        if marker.is_file() and not marker.is_symlink():
            try:
                meta = read(marker)
                if (meta.get('pcd_sha256') == item['sha256'] and meta.get('backend') == 'bievr-gravity-v1'
                        and re.fullmatch('[0-9a-f]{64}', meta.get('profile_sha256', ''))):
                    item['profile_sha256'] = meta['profile_sha256']
            except (OSError, ValueError, TypeError, AttributeError):
                pass  # This does not change the on-board localization interlock.
        maps.append(item)
    return dict(maps=maps, recordings=[
        dict(name=p.name, size=sum(f.stat().st_size for f in files),time=int(p.stat().st_mtime))
        for p,files in web_bags()])


def main(args):
    if args == ['catalog']:
        return catalog()
    if len(args)==4 and args[0]=='preview':
        return preview(args[1],int(args[2]),int(args[3]))
    if args==['status']:
        return status()
    if args[0]=='download' and len(args)==2:
        path = next((p for token, _, p in saved_web_maps() if token == args[1]), None)
        check(path is not None, '未找到已保存的地图。')
        with path.open('rb') as f:
            shutil.copyfileobj(f,sys.stdout.buffer)
        return
    check(os.geteuid()==0,'需要 GOS 管理权限启动或结束机载录制。')
    if args[0]=='worker' and len(args)==2:
        worker(args[1])
        return
    WEB.mkdir(exist_ok=True)
    with (WEB/'lock').open('a') as f:
        fcntl.flock(f,fcntl.LOCK_EX)
        if args == ['check-idle']:
            check(read(STATE).get('phase') not in ACTIVE and not running(), '请等待机载录制或重建结束。')
            require_idle()
            return dict(idle=True)
        if args[0]=='stop' and len(args)==2:
            return stop(args[1])
        if args[0]=='start' and len(args)==2:
            return begin(args[1])
        if args[0]=='start' and len(args)==3 and args[2]=='discard-after-success':
            return begin(args[1], keep_bag=False)
        if args[0]=='cleanup' and len(args)==4:
            return cleanup(*args[1:])
        if args[0]=='rebuild' and len(args)==3:
            return begin(args[1],args[2])
        raise ValueError('未知操作。')


if __name__=='__main__':
    try:
        result=main(sys.argv[1:])
        if result is not None:
            print(json.dumps(dict(result,ok=True),ensure_ascii=False))
    except Exception as e:
        print(json.dumps(dict(ok=False,error=str(e)[:260]),ensure_ascii=False))
        sys.exit(1)
