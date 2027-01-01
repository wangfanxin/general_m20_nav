"""Local editor adapter. No login or connection until an explicit operator request."""
import filecmp
import hashlib
import json
import math
import os
import re
import shlex
import socket
import subprocess
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
REMOTE = '/var/opt/robot/data/fyp_nav_ws/m20-bievr/mapper/record.py'
NAV = str(Path(REMOTE).parents[2]/'m20-mapping-nav/SCAN-Planner-Ros2/deploy/gos/m20_gos.sh')
DEST = 'user@10.21.31.104'
NOS = 'user@10.21.31.106'


def vault(action, value='', *, nos=False):
    """Use only the dedicated M20 entry. Never send credentials to the browser."""
    script = HERE.parents[1]/'deploy/windows'/'m20_recorder_vault.ps1'
    try:
        path = subprocess.check_output(['wslpath','-m',str(script)],text=True,timeout=5).strip()
        return subprocess.run(
            ['powershell.exe','-NoLogo','-NoProfile','-NonInteractive','-WindowStyle','Hidden',
             '-ExecutionPolicy','Bypass','-File',path,'-Action',action] + (['-Nos'] if nos else []),
            input=value.encode(),stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
            timeout=12,check=True).stdout.decode()
    except (OSError, UnicodeError, subprocess.SubprocessError):
        raise RuntimeError('Windows 凭据管理器不可用。请检查当前 Windows 用户或取消勾选记住密码。') from None


def credential(*, nos=False):
    # Windows PowerShell 5.1 opens the native credential dialog. No password in HTML or argv.
    script = """$ErrorActionPreference='Stop'
[Console]::OutputEncoding=New-Object System.Text.UTF8Encoding($false)
$c=Get-Credential -UserName 'user' -Message 'M20 GOS 10.21.31.104 - SSH / sudo'
if($c){[Console]::Write($c.GetNetworkCredential().Password)}"""
    if nos:
        script = script.replace('GOS 10.21.31.104', 'NOS 10.21.31.106')
    result = subprocess.run(['powershell.exe','-NoProfile','-WindowStyle','Hidden','-Command',script],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=100)
    if result.returncode or not result.stdout:
        raise RuntimeError('已取消登录或未能打开 Windows 凭据窗口。')
    return result.stdout.decode()


def arguments(action, body):
    if action in ('nav-join','nav-enter'):
        return ['status']
    if action in ('nav-claim','nav-release','nav-factory','nav-pause','nav-owner','nav-diagnostics','nav-relocalize'):
        token = body.get('chassis_id')
        if not isinstance(token,str) or not re.fullmatch('[a-f0-9]{24}',token):
            raise ValueError('请重新连接当前实机定位会话。')
        return [token]
    if action == 'nav-stop' and body.get('confirm_idle') is True:
        return ['stop']
    if action == 'restore' and body.get('confirm_idle') is True:
        return ['check-idle']
    if action in ('connect','status','disconnect','sync','forget'):
        return ['status']
    if action in ('start','rebuild'):
        name=body.get('name','')
        if not isinstance(name,str) or not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,79}',name):
            raise ValueError('地图名长度 1–80，请用英文、数字或下划线开头。')
        if action=='start':
            return [action,name]+(['discard-after-success'] if body.get('keep_bag') is False else [])
        bag=body.get('bag','')
        if isinstance(bag,str) and re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,127}',bag):
            return [action,name,bag]
    if action=='cleanup' and body.get('confirmed') is True and body.get('kind') in ('map','bag'):
        key = body.get('key')
        if isinstance(key,str) and re.fullmatch('[A-Za-z0-9_][A-Za-z0-9_.-]{0,127}',key):
            return [action,body['kind'],key]
    if action in ('stop','download','preview'):
        token=body.get('id','')
        if isinstance(token,str) and re.fullmatch('[0-9a-f]{16}',token):
            if action == 'preview':
                offsets = [body.get(k,0) for k in ('offset','pose')]
                if any(type(n) is not int or not 0 <= n <= 3000000 for n in offsets):
                    raise ValueError('无效预览位置。')
                return [action, token, *map(str, offsets)]
            return [action,token]
    raise ValueError('无效录制请求。')


class DesktopRecorder:
    def __init__(self, maps_dir):
        self.maps = Path(maps_dir)
        self.lock = threading.Lock()
        self.session = tempfile.TemporaryDirectory(prefix='m20-gos-',dir='/tmp')
        self.secret = self.expiry = None
        self.sync_key = None
        self.local_files = {}
        self.library = []
        self.forward = None

    def _ssh(self, *, nos=False):
        proxy = HERE.parents[1]/'deploy/windows'/'m20_wifi_ssh.ps1'
        path = subprocess.check_output(['wslpath','-m',str(proxy)],text=True).strip()
        # A NOS operation must never reuse the GOS master connection.
        channel = (['-o','ControlMaster=no','-S','none'] if nos else
                   ['-o','ControlMaster=auto','-o','ControlPersist=60','-S',self.session.name+'/gos'])
        return ['ssh','-T','-o','ConnectTimeout=10','-o','StrictHostKeyChecking=yes', *channel,
                '-o','NumberOfPasswordPrompts=1','-o','ServerAliveInterval=10',
                '-o','ServerAliveCountMax=2','-o','ProxyCommand=powershell.exe -NoProfile '
                '-ExecutionPolicy Bypass -File '+shlex.quote(path)+' -RobotHost %h']

    def _close(self):
        self.secret = None
        self.forward = None
        self.sync_key = None
        if self.expiry:
            self.expiry.cancel()
            self.expiry = None
        if (Path(self.session.name)/'gos').exists():
            subprocess.run(['ssh','-S',self.session.name+'/gos','-O','exit',DEST],
                           capture_output=True, timeout=4)

    def _expire(self):
        with self.lock:
            if threading.current_thread() is self.expiry:
                # A visible online editor keeps its own SSH channels active.
                # Drop the password without breaking telemetry. The SSH master
                # exits on its own after 60 seconds without any open channel.
                if self.forward:
                    self.secret = self.sync_key = self.expiry = None
                else:
                    self._close()

    def _run(self, args, out=None):
        sudo = args[0] in ('start','stop','rebuild','check-idle','cleanup')
        cmd = (['sudo','-S','-p',''] if sudo else []) + ['python3', REMOTE] + args
        if args[0] == 'track':
            # Read only the optimized XYZ from the same published job. Older GOS
            # releases already write this CSV and need no service upgrade.
            token = arguments('download', {'id': args[1]})[1]
            csv = Path(REMOTE).parents[1]/'results'/('web_'+token+'_map')/'keyposes.csv'
            cmd = ['cut', '-d,', '-f11-13', str(csv)]
        env = dict(os.environ, SSH_ASKPASS=str(HERE/'askpass.sh'), SSH_ASKPASS_REQUIRE='force',
                   DISPLAY=':0', M20_RECORDER_LOGIN=self.secret)
        result = subprocess.run(self._ssh()+[DEST,shlex.join(cmd)], env=env, stderr=subprocess.PIPE,
                                stdout=out if out else subprocess.PIPE,
                                input=(self.secret+'\n').encode() if sudo else b'',
                                timeout=120 if out else 24)
        if result.returncode==255 or (result.returncode and b'sudo:' in result.stderr):
            self._close()
            raise RuntimeError('GOS 登录失败或连接中断。请检查 Wi-Fi 和 SSH 主机指纹。若密码已更改，请清除已保存的密码再连接。')
        if out:
            if result.returncode:
                raise RuntimeError('地图下载中断或任务已变更。请刷新状态。')
            return
        if args[0] == 'track':
            return result.stdout if result.returncode == 0 else b''
        try:
            return json.loads(result.stdout)
        except ValueError:
            raise RuntimeError('未收到机载录制服务的有效响应，请检查 GOS 安装。') from None

    def _restore(self, remember, *, pause=False, standby=None, mapping=False):
        if pause and not mapping:
            self._nav_command(['nav-check-mode'])
        cached = vault('read', nos=True) if remember else ''
        secret = cached or credential(nos=True)
        # After the interactive prompt, check the actual GOS processes again.
        if standby:
            self._check_standby(standby)
        else:
            check = self._run(['check-idle'])
            if not check.get('ok') or check.get('idle') is not True:
                raise RuntimeError(check.get('error') or '未确认 GOS 空闲，已取消恢复。')
        if pause and not cached and not mapping:
            self._nav_command(['nav-check-mode'])
        env = dict(os.environ, SSH_ASKPASS=str(HERE/'askpass.sh'), SSH_ASKPASS_REQUIRE='force',
                   DISPLAY=':0', M20_RECORDER_LOGIN=secret)
        cmd = ("sudo -S -p '' systemctl stop planner.service && sleep 2 && systemctl show -p ActiveState --value planner.service"
               if pause else "sudo -S -p '' systemctl start planner.service && sleep 2 && systemctl is-active planner.service")
        result = subprocess.run(self._ssh(nos=True)+[NOS, cmd], env=env, capture_output=True,
                                input=(secret+'\n').encode(), timeout=30)
        if result.returncode or result.stdout.strip().splitlines()[-1:] != [b'inactive' if pause else b'active']:
            raise RuntimeError('未确认原厂服务状态。请检查 NOS 登录、SSH 主机指纹和 planner.service。')
        msg = 'NOS 原厂规划已暂停。' if pause else 'NOS 已确认原厂局部规划服务运行中。'
        if remember and not cached:
            try:
                vault('write', secret, nos=True)
            except RuntimeError:
                msg += '本次未保存 NOS 密码。'
        return dict(ok=True, connected=True, notice=msg)

    def _editor_url(self):
        # Use the authenticated Wi-Fi connection, even when Windows routes
        # private addresses over Ethernet. Never reuse somebody else's port.
        master = ['ssh','-S',self.session.name+'/gos','-O']
        if self.forward:
            port,pid = self.forward
            probe = subprocess.run(master+['check',DEST],capture_output=True,timeout=5)
            if not probe.returncode and pid in probe.stderr:
                return f'http://127.0.0.1:{port}'
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0))
            port = sock.getsockname()[1]
        probe = subprocess.run(master+['check',DEST],capture_output=True,timeout=5)
        pid = re.search(rb'pid=\d+\)',probe.stderr)
        if probe.returncode or not pid:
            raise RuntimeError('SSH 会话已断开，请重连。')
        result = subprocess.run(master+['forward','-L',f'127.0.0.1:{port}:127.0.0.1:8088',DEST],
                                capture_output=True,timeout=8)
        if result.returncode:
            raise RuntimeError('无法转发机载编辑器端口，请重连。')
        self.forward = (port,pid[0])
        return f'http://127.0.0.1:{port}'

    def _nav_command(self, args):
        # Callers provide only a fixed action, plus a verified catalog filename.
        cmd = ['sudo','-S','-p','','bash',NAV,*args]
        env = dict(os.environ, SSH_ASKPASS=str(HERE/'askpass.sh'), SSH_ASKPASS_REQUIRE='force',
                   DISPLAY=':0', M20_RECORDER_LOGIN=self.secret)
        result = subprocess.run(self._ssh()+[DEST,shlex.join(cmd)],env=env,capture_output=True,
                                input=(self.secret+'\n').encode(),timeout=100)
        if result.returncode:
            if args == ['nav-check-mode']:
                raise RuntimeError('未确认机载导航模式，未暂停原厂规划。请用遥控器切至导航模式，停稳后再试。')
            if args[0]=='nav-relocalize':
                raise RuntimeError('未确认 BIEVR 重启，请先交还底盘并停稳，再查看诊断日志。')
            raise RuntimeError('机载命令未确认成功。请检查连接、定位校验及 step1_nav.log。')
        return result.stdout

    def _bridge(self, instance):
        url = self._editor_url()
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(url+'/api/live',timeout=2) as response:
            live = json.load(response).get('live') or {}
        b = live.get('bridge_status') or {}
        if not live.get('bridge_alive') or b.get('chassis_id') != instance or b.get('dryrun') is not False:
            raise RuntimeError('机载会话已改变或桥接已断开，请重连。')
        return b

    def _check_standby(self, instance):
        b = self._bridge(instance)
        if b.get('chassis_claimed') is not False or b.get('control_session'):
            raise RuntimeError('尚未确认底盘已交还。')
        if not b.get('stationary'):
            raise RuntimeError('请等机器狗停稳后再切换。')
        return b

    def _owner(self):
        # Query only. Opening the live view never prompts for a NOS credential.
        secret = vault('read',nos=True)
        if not secret:
            return None
        env = dict(os.environ, SSH_ASKPASS=str(HERE/'askpass.sh'), SSH_ASKPASS_REQUIRE='force',
                   DISPLAY=':0', M20_RECORDER_LOGIN=secret)
        r = subprocess.run(self._ssh(nos=True)+[NOS,'systemctl show -p ActiveState --value planner.service'],
                           env=env,capture_output=True,timeout=8)
        return {b'active': True,b'inactive': False}.get(r.stdout.strip()) if not r.returncode else None

    def _handoff(self, action, instance):
        if action == 'nav-diagnostics':
            return dict(ok=True,**json.loads(self._nav_command([action]).splitlines()[-1]))
        if action == 'nav-relocalize':
            self._check_standby(instance)
            self._nav_command([action,instance])
            return dict(ok=True,notice='BIEVR 已重启。静置约 4 秒，若无位姿，请在地图上拖动重定位。')
        if action == 'nav-owner':
            return dict(ok=True,factory=self._owner())
        if action in ('nav-release','nav-factory'):
            self._nav_command(['nav-chassis',instance,'release'])
            if action == 'nav-release':
                return dict(ok=True,notice='已交还底盘，保持定位。')
            for _ in range(15):
                b = self._bridge(instance)
                if b.get('chassis_claimed') is False and b.get('stationary'):
                    break
                time.sleep(.2)
            self._restore(True,standby=instance)
            return dict(ok=True,factory=True,notice='已恢复原厂规划，保持定位。')
        if action not in ('nav-claim','nav-pause'):
            raise ValueError('未知的控制权操作。')
        b = self._check_standby(instance)
        if b.get('usage_mode') != 1 or b.get('motion_state') != 17:
            raise RuntimeError('请先用遥控器切至导航模式并停稳。')
        self._restore(True,pause=True,standby=instance)
        if action == 'nav-claim':
            self._nav_command(['nav-chassis',instance,'claim'])
        return dict(ok=True,factory=False,notice='已接管，等待开始巡检。' if action=='nav-claim' else '原厂规划已暂停。')

    def _navigation(self, action, body, current):
        if action in ('nav-claim','nav-release','nav-factory','nav-pause','nav-owner','nav-diagnostics','nav-relocalize'):
            return self._handoff(action,body['chassis_id'])
        state = self._run(['status'])
        if not state.get('ok') or state.get('phase') not in ('idle','done','error'):
            raise RuntimeError('请先检查机载状态并等待录制、重建结束。')
        if action == 'nav-stop':
            instance = body.get('chassis_id')
            if instance:
                arguments('nav-release',body)
                self._handoff('nav-release',instance)
            self._nav_command(['stop'])
            if self._run(['check-idle']).get('idle') is not True:
                raise RuntimeError('尚未确认导航已结束，请保持原厂规划暂停。')
            try:
                self._restore(True)
            except (OSError, RuntimeError, subprocess.SubprocessError):
                return dict(ok=True, factory=None, notice='巡检和定位已关闭。未确认原厂规划恢复，请在录制页重试恢复。')
            return dict(ok=True, factory=True, notice='已结束巡检、关闭定位并恢复原厂规划。')
        url = self._editor_url()
        # Only the operator's real-mode button can enter. Reopening an active
        # session must not start another bridge, stop NOS or resend a path.
        entering = action == 'nav-enter'
        if entering:
            action = 'nav-standby' if self._run(['check-idle']).get('idle') is True else 'nav-join'
        start = action != 'nav-join'
        if start:
            # The browser supplies no remote path. Resolve by content, not by basename.
            if not current or not current.desktop or body.get('map_id') != current.map_id:
                raise ValueError('地图已切换，请刷新后重试。')
            sha = current.desktop.digest
            matches = [m for m in self._run(['catalog']).get('maps',[])
                       if m.get('sha256') == sha and m.get('profile_sha256')]
            if len(matches)!=1:
                raise ValueError('当前图与机载 BIEVR 地图不匹配，请从录制页同步后选图。')
            name = arguments('start',matches[0])[1]+'.pcd'
            check = self._run(['check-idle'])
            if check.get('idle') is not True:
                raise RuntimeError(check.get('error') or '机载已有任务，请使用重连。')
            if self._run(['check-idle']).get('idle') is not True:
                raise RuntimeError('机载任务发生变化，已取消启动。')
            self._nav_command([action,'--pcd',name,'--gait','basic','--port','8088'])
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        for _ in range(25 if start else 2):
            try:
                with opener.open(url+'/api/state',timeout=2) as response:
                    s = json.load(response)
                live = s.get('live') or {}
                dry = (live.get('bridge_status') or {}).get('dryrun')
                if (s.get('profile')=='mapping-nav' and s.get('online') and s.get('pct_strategy')=='wide'
                        and (action != 'nav-standby' or (live.get('bridge_status') or {}).get('chassis_id'))
                        and live.get('bridge_alive') and isinstance(dry,bool)
                        and (not start or (s.get('pcd_name')==name and dry is False))):
                    return dict(ok=True, url=url, dryrun=dry, map=s['pcd_name'], joined=not start)
            except (OSError, ValueError):
                pass
            time.sleep(1)
        raise RuntimeError('未确认机载编辑器和桥接状态。请检查机载任务，勿重复启动。')

    def _save_track(self, path, item):
        dest = path.with_suffix('.bievr.json')
        digest = item.get('sha256')
        if not digest:
            return
        if dest.exists():
            try:
                if json.loads(dest.read_text()).get('sha256') == digest:
                    return
            except (ValueError, AttributeError):
                pass
        data = self._run(['track', item['id']])
        if not data or not data.startswith(b'ox,oy,oz\n'):
            return
        poses = []
        for row in data.splitlines()[1:]:
            xyz = [round(float(v), 4) for v in row.split(b',')]
            if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
                return
            poses.append(xyz)
        if len(poses) < 3:
            return
        with tempfile.TemporaryDirectory(dir=self.maps) as tmp:
            artifact = Path(tmp)/dest.name
            artifact.write_text(json.dumps(dict(sha256=digest, id=item['id'], xyz=poses)))
            artifact.replace(dest)

    def _download(self, args, metadata=None):
        s=metadata or self._run(['status'])
        if s.get('id')!=args[1] or (not metadata and s.get('phase')!='done'):
            raise ValueError('任务已变更或地图尚未完成。')
        name=s['name']
        arguments('start',{'name':name})
        self.maps.mkdir(parents=True,exist_ok=True)
        target = self.maps / (name+'.pcd')
        alternate = self.maps / (name+'_'+args[1]+'.pcd')
        digest = s.get('sha256')
        def matches(path):
            h = hashlib.sha256()
            with path.open('rb') as src:
                for chunk in iter(lambda: src.read(1024*1024), b''):
                    h.update(chunk)
            return h.hexdigest() == digest
        if digest:
            for candidate in (target, alternate):
                if candidate.is_file() and matches(candidate):
                    return dict(ok=True, filename=candidate.name, added=False)
        with tempfile.NamedTemporaryFile(dir=self.maps) as f:
            self._run(args, f)
            size=f.seek(0,2)
            f.seek(0)
            header=f.read(1024).partition(b'DATA binary\n')
            if not header[1] or size!=len(header[0])+len(header[1])+16*int(s['points']):
                raise RuntimeError('地图传输不完整，请重试。')
            if digest and not matches(Path(f.name)):
                raise RuntimeError('地图校验失败，请重试。')
            if target.exists() and not filecmp.cmp(f.name,target,shallow=False):
                target = alternate
            if target.exists():
                if not filecmp.cmp(f.name,target,shallow=False):
                    raise RuntimeError('本地已有同名地图，未覆盖。')
            else:
                os.link(f.name,target)
        return dict(ok=True,filename=target.name,added=True)

    def _sync_saved(self, state, force=False):
        # One catalog read per completed session. Never transfer a map during capture.
        if state.get('phase') not in ('idle', 'done', 'error'):
            return
        token = state.get('id')
        key = (token, state['phase'])
        if force or self.sync_key != key:
            self.sync_key = None
            catalog = self._run(['catalog'])
            if not catalog.get('ok'):
                raise RuntimeError('未能列出机载地图，请重新同步。')
            added = []
            files = {}
            for item in sorted(catalog['maps'], key=lambda m: m['id'] != token):
                args = arguments('download', item)
                result = self._download(args, item)
                files[item['id']] = result['filename']
                profile = item.get('profile_sha256')
                if profile and re.fullmatch('[0-9a-f]{64}', profile):
                    marker = (self.maps / result['filename']).with_suffix('.localization.json')
                    binding = dict(backend='bievr-gravity-v1', pcd_sha256=item['sha256'],
                                   profile_sha256=profile)
                    if not marker.exists():
                        with tempfile.TemporaryDirectory(dir=self.maps) as tmp:
                            artifact = Path(tmp)/marker.name
                            artifact.write_text(json.dumps(binding))
                            os.link(artifact, marker)
                    elif json.loads(marker.read_text()) != binding:
                        raise RuntimeError('本地定位标记与机载版本不一致，未覆盖。')
                try:
                    self._save_track(self.maps / result['filename'], item)
                except (ValueError, OSError, RuntimeError, subprocess.TimeoutExpired):
                    # The map is usable without the optional display layer.
                    state['track_warning'] = '建图轨迹未同步，可稍后重新同步。'
                if result['added']:
                    added.append(result['filename'])
            self.local_files = files
            self.library = [dict(m, kind='map', key=m['id'], local=files.get(m['id'])) for m in catalog['maps']]
            self.library += [dict(b, kind='bag', key=b['name']) for b in catalog.get('recordings',[])]
            self.sync_key = key
            state['synced_maps'] = added
        state['local_file'] = self.local_files.get(token)
        state['library'] = self.library

    def _cleanup(self, args, current):
        _, kind, key = args
        item = next((i for i in self.library if i['kind']==kind and i['key']==key),None)
        if not item:
            raise ValueError('文件列表已变化，请同步后重试。')
        local = None
        if kind=='map':
            if not current or not current.desktop or current.desktop.digest==item['sha256']:
                raise ValueError('不能清理当前地图。请先切换地图。')
            local = self.maps/item['local']
            if (local.parent!=self.maps or local.is_symlink() or not local.is_file()
                    or hashlib.sha256(local.read_bytes()).hexdigest()!=item['sha256']):
                raise ValueError('本地文件已变化，请先同步。')
            for suffix, field in (('.bievr.json','sha256'),('.localization.json','pcd_sha256')):
                side = local.with_suffix(suffix)
                if side.exists() and (side.is_symlink() or json.loads(side.read_text()).get(field)!=item['sha256']):
                    raise ValueError('本地附属文件有变化，未清理。')
        result = self._run(args+[item.get('sha256','-')])
        if result.get('ok'):
            self.sync_key = None
            if local:
                local.unlink()
                for suffix in ('.bievr.json','.localization.json'):
                    local.with_suffix(suffix).unlink(missing_ok=True)
        return result

    def request(self,action,body,*,current=None):
        args=arguments(action,body)
        with self.lock:
            if action in ('disconnect','forget'):
                self._close()
                if action=='forget':
                    vault('forget')
                    vault('forget', nos=True)
                return dict(ok=True,connected=False)
            save = False
            if (action=='connect' or action.startswith('nav-')) and not self.secret:
                remember = body.get('remember') is True
                cached = vault('read') if remember else ''
                self.secret = cached or credential()
                save = remember and not cached
            if not self.secret:
                return dict(ok=False, connected=False, error='请先连接机器狗。')
            if self.expiry:
                self.expiry.cancel()
            self.expiry=threading.Timer(1800,self._expire)
            self.expiry.daemon=True
            self.expiry.start()
            if action.startswith('nav-'):
                if save:
                    if not self._run(['status']).get('ok'):
                        raise RuntimeError('未连接机载服务。')
                    vault('write',self.secret)
                return self._navigation(action,body,current)
            if action=='download':
                return self._download(args)
            if action=='restore':
                try:
                    return self._restore(body.get('remember') is True)
                except RuntimeError as e:
                    return dict(ok=False, connected=self.secret is not None, error=str(e))
            if action=='start':
                # Recording is operator-led. No navigation mode or chassis request is needed.
                self._restore(body.get('remember_nos') is True, pause=True, mapping=True)
            try:
                state = self._cleanup(args,current) if action=='cleanup' else self._run(args)
            except Exception:
                if action=='connect':
                    self._close()
                raise
            if action=='connect' and not state.get('ok'):
                self._close()
            if state.get('ok'):
                if save:
                    try:
                        vault('write', self.secret)
                    except RuntimeError:
                        state['login_warning'] = '已连接，未能保存密码，本次连接仍可使用。'
                try:
                    self._sync_saved(state, force=action in ('connect','sync'))
                    state['library'] = [dict(i,selected=bool(current and current.desktop
                                            and current.desktop.digest==i.get('sha256')))
                                        for i in state.get('library',[])]
                except (OSError, ValueError, KeyError, RuntimeError, subprocess.TimeoutExpired):
                    state['sync_error'] = '地图仍在机上，本地同步未完成。请检查连接与可用空间，再点同步。'
            return dict(state,connected=self.secret is not None)
