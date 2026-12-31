"""Regression checks for desktop and GOS mapping. No SSH, Docker or robot required."""
import base64
import hashlib
import json
from pathlib import Path
import struct
import sys
import threading
from urllib import error, request

import pytest
import numpy as np

import desktop
import record
import start_localizer


def test_bievr_prior_is_bound_to_exact_profile(tmp_path):
    root = tmp_path / "bievr"
    (root / "mapper").mkdir(parents=True)
    exe = root / "bievr_localize"
    exe.touch(mode=0o755)
    yaml = root / "mapper/m20.yaml"
    yaml.write_text("lidar_to_imu_ms: 22")
    pcd = tmp_path / "new.pcd"
    pcd.write_bytes(b'one')
    tag = pcd.with_suffix('.localization.json')
    tag.write_text(json.dumps(dict(backend='bievr-gravity-v1',
                                   pcd_sha256=start_localizer.digest(pcd),
                                   profile_sha256=start_localizer.digest(yaml))))
    start_localizer.verify(root, pcd)
    pcd.write_bytes(b'two')
    with pytest.raises(ValueError):
        start_localizer.verify(root, pcd)
    pcd.write_bytes(b'one')
    yaml.write_text("lidar_to_imu_ms: 0")
    with pytest.raises(ValueError):
        start_localizer.verify(root, pcd)

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/planner/plan_manage/scripts"))
import map_route_editor as editor


def test_publish_binds_map_track_and_profile_without_overwrite(tmp_path, monkeypatch):
    monkeypatch.setattr(record,'ROOT',tmp_path)
    (tmp_path/'mapper').mkdir()
    (tmp_path/'mapper/m20.yaml').write_text('profile')
    (tmp_path/'keyposes.csv').write_text('ox,oy,oz\n0,0,0\n1,0,0\n2,0,0\n')
    src,dst=tmp_path/'cloud.pcd',tmp_path/'field.pcd'
    src.write_bytes(b'pcd')
    record.publish(src,dst,'0123456789abcdef')
    track=json.loads(dst.with_suffix('.bievr.json').read_text())
    marker=json.loads(dst.with_suffix('.localization.json').read_text())
    assert dst.samefile(src) and track['xyz'][-1]==[2.,0.,0.]
    assert marker['pcd_sha256']==track['sha256']==hashlib.sha256(b'pcd').hexdigest()
    another=tmp_path/'other.pcd'
    another.with_suffix('.localization.json').write_text('old')
    with pytest.raises(FileExistsError):
        record.publish(src,another,'1111111111111111')
    assert not another.exists() and not another.with_suffix('.bievr.json').exists()
    assert another.with_suffix('.localization.json').read_text()=='old'


def test_nav_requires_explicit_mode_current_map_and_idle(tmp_path,monkeypatch):
    from types import SimpleNamespace
    d=desktop.DesktopRecorder(tmp_path)
    d.secret='fixture'
    seen=[]
    body=dict(map_id='current',confirm_idle=True)
    cache=SimpleNamespace(map_id='current',desktop=SimpleNamespace(digest='sha'))
    monkeypatch.setattr(d,'_editor_url',lambda:'http://127.0.0.1:18089')
    monkeypatch.setattr(d,'_nav_command',lambda a:seen.append(a))
    monkeypatch.setattr(d,'_restore',lambda remember,pause=False: seen.append(('NOS',pause)))
    status=dict(ok=True,phase='recording',idle=True,maps=[])
    monkeypatch.setattr(d,'_run',lambda a:status)
    response=dict(profile='mapping-nav',online=True,pct_strategy='wide',pcd_name='site.pcd',
                  live=dict(bridge_alive=True,bridge_status=dict(dryrun=True)))
    class Fake:
        def open(self,url,timeout):
            import io
            return io.StringIO(json.dumps(response))
    monkeypatch.setattr(desktop.urllib.request,'build_opener',lambda *a:Fake())
    def call(action,b=body):
        return d.request(action,b,current=cache)
    try:
        for action in ('nav-stop','nav-dryrun','nav-live'):
            with pytest.raises(ValueError):
                call(action,{})
        with pytest.raises(ValueError):
            call('nav-live')
        with pytest.raises(RuntimeError):
            call('nav-stop')
        status.update(phase='done')
        with pytest.raises(ValueError):
            call('nav-dryrun')
        status.update(maps=[dict(name='site',sha256='sha',profile_sha256='profile')],idle=False)
        with pytest.raises(RuntimeError):
            call('nav-live',dict(body,confirm_chassis=True))
        assert call('nav-join')['ok'] and not seen
        assert call('nav-enter',dict(map_id='current'))['joined'] and not seen
        status.update(idle=True)
        assert call('nav-dryrun')['dryrun'] and seen[0][:3]==['nav-dryrun','--pcd','site.pcd']
        response['live']['bridge_status']['dryrun']=False
        assert not call('nav-live',dict(body,confirm_chassis=True))['dryrun']
        assert seen[1]==('NOS',True) and seen[2][0]=='nav-live'
        assert call('nav-stop')['ok'] and seen[3]==['stop']
        assert not call('nav-enter',dict(map_id='current'))['joined']
        assert seen[4]==('NOS',True) and seen[5][0]=='nav-live'
    finally:
        d._close()
        d.session.cleanup()


def test_remember_after_connection_and_forget(tmp_path, monkeypatch):
    saved, prompts = {}, []
    def vault(action, value='', *, nos=False):
        if action == 'write':
            saved['entry'] = value
        elif action == 'forget':
            saved.clear()
        return saved.get('entry', '')
    def prompt():
        prompts.append(True)
        return 'fixture-only'
    monkeypatch.setattr(desktop, 'vault', vault)
    monkeypatch.setattr(desktop, 'credential', prompt)
    def run(self, args):
        return dict(ok=True,phase='idle',maps=[])
    monkeypatch.setattr(desktop.DesktopRecorder, '_run', run)
    for _ in range(2):
        r = desktop.DesktopRecorder(tmp_path)
        try:
            assert not r.request('status', {})['connected']
            reply = r.request('connect', {'remember': True})
            assert reply['connected'] and 'fixture-only' not in json.dumps(reply)
            assert saved['entry']=='fixture-only' and len(prompts)==1
            assert not r.request('disconnect', {})['connected'] and r.secret is None
        finally:
            r._close()
            r.session.cleanup()
    r = desktop.DesktopRecorder(tmp_path)
    try:
        r.request('connect', {'remember': False})
        assert len(prompts)==2
        assert not r.request('forget', {})['connected'] and not saved and not r.secret
        def failed(args):
            raise RuntimeError('offline')
        monkeypatch.setattr(r, '_run', failed)
        with pytest.raises(RuntimeError):
            r.request('connect', {'remember': True})
        assert not saved and r.secret is None
    finally:
        r._close()
        r.session.cleanup()


def test_restore_requires_confirmation_idle_and_independent_nos(tmp_path, monkeypatch):
    d = desktop.DesktopRecorder(tmp_path)
    try:
        with pytest.raises(ValueError):
            d.request('restore', {})
        b = {'confirm_idle': True}
        assert not d.request('restore', b)['ok']
        d.secret = 'gos-fixture'
        monkeypatch.setattr(desktop, 'credential', lambda *, nos: 'nos-fixture' if nos else None)
        monkeypatch.setattr(d, '_run', lambda a: dict(ok=True, idle=False))
        assert not d.request('restore', b)['ok']
        monkeypatch.setattr(d, '_run', lambda a: dict(ok=True, idle=a==['check-idle']))
        monkeypatch.setattr(d, '_ssh', lambda *, nos: ['ssh', '-S', 'none'] if nos else [])
        def run(cmd, **kwargs):
            assert cmd[1:4] == ['-S', 'none', desktop.NOS]
            assert 'systemctl start planner.service' in cmd[-1]
            assert 'global_planner' not in cmd[-1] and 'stop' not in cmd[-1]
            assert kwargs['input'] == b'nos-fixture\n'
            return desktop.subprocess.CompletedProcess(cmd, 0, stdout=b'active\n')
        monkeypatch.setattr(desktop.subprocess, 'run', run)
        assert d.request('restore', b)['ok']
        assert d.secret == 'gos-fixture'
    finally:
        d._close()
        d.session.cleanup()


def test_http_scope(tmp_path, monkeypatch):
    state = editor.EditorAppState(maps_dir=tmp_path, routes_dir=tmp_path)
    for enabled in ("0", "1"):
        monkeypatch.setenv("M20_DESKTOP_CAPTURE", enabled)
        http = editor.create_http_server(state, host="127.0.0.1", port=0)
        thread = threading.Thread(target=http.serve_forever, daemon=True)
        thread.start()
        try:
            url = f"http://127.0.0.1:{http.server_port}"
            with request.urlopen(url) as page:
                content = page.read()
                assert (b'id="recOpen"' in content) == (enabled == "1")
            if enabled == "1":
                with request.urlopen(url + "/record") as page:
                    content = page.read()
                    assert b'id="map"' in content and b'id="start"' in content
                    assert b'id="mapSelect"' in content and b'id="editorOpen"' in content
                    assert b"history.pushState" in content and b"link.target='_blank'" not in content
            headers = {"Origin": url, "X-M20-Recorder": "1", "Content-Type": "application/json"}
            def status(h):
                return request.urlopen(request.Request(url + "/api/record/status", b"{}", h))
            for h in ({}, dict(headers, Origin="http://localhost")):
                with pytest.raises(error.HTTPError) as exc:
                    status(h)
                assert exc.value.code == 403
            if enabled == "1":
                with status(headers) as response:
                    assert json.load(response)["connected"] is False
            else:
                with pytest.raises(error.HTTPError) as exc:
                    status(headers)
                assert exc.value.code == 403
        finally:
            http.shutdown()
            thread.join()
            http.server_close()


def test_job_guards(tmp_path, monkeypatch):
    monkeypatch.setattr(record, "MAPS", tmp_path)
    monkeypatch.setattr(record, "STATE", tmp_path / "current.json")
    record.target("mine").touch()
    with pytest.raises(RuntimeError):
        record.target("mine")
    with pytest.raises(RuntimeError):
        record.target("bad/name")
    record.store(dict(id="1"*16, phase="starting"))
    with pytest.raises(RuntimeError):
        record.stop("2"*16)
    for action, body in (("rebuild", {"name": "good", "bag": "../other"}),
                         ("stop", {"id": "bad"}), ("worker", {}), ("start", {"name": ""})):
        with pytest.raises(ValueError):
            desktop.arguments(action, body)


def test_reconnect_preview(tmp_path, monkeypatch):
    token = "f"*16
    monkeypatch.setattr(record, "WEB", tmp_path)
    live = tmp_path / token / "live"
    live.mkdir(parents=True)
    cloud = struct.pack("<hhhH", -2, 1, 5, 1) * 60001
    path = struct.pack("<ffff", 1, 2, 3, .5) * 20
    (live / "cloud.bin").write_bytes(cloud)
    (live / "trail.bin").write_bytes(path)
    (live / "recent.bin").write_bytes(cloud[:8])
    monkeypatch.setattr(record, "status", lambda: dict(id=token, preview=dict(voxels=60001, poses=20)))
    first = record.main(desktop.arguments("preview", dict(id=token)))
    last = record.main(desktop.arguments("preview", dict(id=token, offset=60000, pose=20)))
    assert base64.b64decode(first["cloud"]) + base64.b64decode(last["cloud"]) == cloud
    assert base64.b64decode(first["trail"]) == path and not last["trail"]
    assert base64.b64decode(last["recent"]) == cloud[:8]
    with pytest.raises(RuntimeError):
        record.preview("c"*16, 0, 0)
    with pytest.raises(ValueError):
        desktop.arguments("preview", dict(id=token, offset=-1))


def test_raw_capture_pipeline(tmp_path, monkeypatch):
    monkeypatch.setattr(record, "WEB", tmp_path)
    monkeypatch.setattr(record, "STATE", tmp_path / "current.json")
    monkeypatch.setattr(record, "BAGS", tmp_path / "bags")
    bag = record.BAGS / "sample"
    bag.mkdir(parents=True)
    v = dict(id="0"*16, phase="starting", bag="sample")
    record.jobdir(v).mkdir()
    record.store(v)
    monkeypatch.setattr(record, "running", lambda: True)
    monkeypatch.setattr(record, "DATA", tmp_path)
    def fake_capture(cmd, **kwargs):
        assert "exec python3 /mapper/capture.py" in cmd[-1]
        assert "--user" in cmd and not any("planner.launch" in x for x in cmd)
        (bag / "metadata.yaml").write_text("/m20/imu\n/LIDAR/POINTS\n")
        (bag / "sample.db3").touch()
        (record.jobdir(v) / "sensors.json").write_text('{"ready":true,"lidar_hz":10,"imu_hz":200}')
        assert record.status()["phase"] == "recording"
        assert record.stop(v["id"])["phase"] == "closing"
        return 0
    monkeypatch.setattr(record.subprocess, "call", fake_capture)
    record.record(v)
    assert record.status()["bags"] == ["sample"]


def test_download_pcd(tmp_path, monkeypatch):
    r = desktop.DesktopRecorder(tmp_path)
    token = "c"*16
    pcd = (b"FIELDS x y z intensity\nPOINTS 5000\nDATA binary\n" +
           struct.pack("<ffff", 0, 0, 0, 1)*2500 + struct.pack("<ffff", 0, 0, 2, 1)*2500)
    def remote(args, out=None):
        if out is None:
            return dict(id=token, phase="done", points=5000, name="stairs")
        out.write(pcd)
    monkeypatch.setattr(r, "_run", remote)
    args = ["download", token]
    first = r._download(args)["filename"]
    assert first == r._download(args)["filename"]
    assert record.validate(tmp_path / first) == 5000
    (tmp_path / first).write_bytes(b"original")
    assert first != r._download(args)["filename"]
    assert (tmp_path / first).read_bytes() == b"original"
    pcd = pcd[:-1]
    with pytest.raises(RuntimeError):
        r._download(args)
    r.session.cleanup()


def test_reconnect_sync_archived_maps(tmp_path, monkeypatch):
    maps = tmp_path / 'maps'
    maps.mkdir()
    local = tmp_path / 'editor'
    local.mkdir()
    monkeypatch.setattr(record, 'ROOT', tmp_path)
    monkeypatch.setattr(record, 'MAPS', maps)
    token = "a"*16
    past = "b"*16
    for name, job in [('stairs', token), ('previous', past), ('unpublished', "c"*16)]:
        folder = tmp_path / 'results' / ('web_'+job+'_map')
        folder.mkdir(parents=True)
        src = folder / 'bievr_loop.pcd'
        src.write_bytes(b"POINTS 5000\nDATA binary\n" + struct.pack('<ffff', 0, 0, 1, 1)*5000)
        if name != 'unpublished':
            (maps / (name+'.pcd')).hardlink_to(src)
    (maps/'nonweb.pcd').write_bytes(b"other")
    binding = dict(backend='bievr-gravity-v1', profile_sha256='3'*64,
                   pcd_sha256=hashlib.sha256((maps/'stairs.pcd').read_bytes()).hexdigest())
    (maps/'stairs.localization.json').write_text(json.dumps(binding))
    (local/'stairs.pcd').write_bytes(b"old local map")
    (local/'stairs.stairwell_zones.json').write_text('{}')
    r = desktop.DesktopRecorder(local)
    calls = []
    def run(args, out=None):
        calls.append(args)
        if args == ['catalog']:
            return dict(ok=True, **record.catalog())
        if args[0] == 'track':
            return b'ox,oy,oz\n0,0,0\n1,0,-.1\n2,0,-.2\n'
        if args[0] == 'download':
            path = next(p for k, _, p in record.saved_web_maps() if k == args[1])
            out.write(path.read_bytes())
    monkeypatch.setattr(r, '_run', run)
    r._sync_saved(dict(id=token, phase='recording'))
    assert not calls
    s = dict(id=token, phase='done')
    r._sync_saved(s)
    assert s['local_file'] == f'stairs_{token}.pcd'
    assert set(s['synced_maps']) == {s['local_file'],'previous.pcd'}
    assert (local/'stairs.pcd').read_bytes() == b'old local map'
    sidecar = (local/s['local_file']).with_suffix('.bievr.json')
    assert json.loads(sidecar.read_text())['id'] == token and len(calls)==5
    assert not (local/'stairs.bievr.json').exists()
    assert json.loads((local/s['local_file']).with_suffix('.localization.json').read_text()) == binding
    assert not (local/'previous.localization.json').exists()
    assert editor.read_track(local/s['local_file'])[-1,2] == -.2
    r._sync_saved(s)
    assert len(calls)==5
    r._sync_saved(s, force=True)
    assert len(calls)==6 and not s['synced_maps']
    sidecar.write_text('{"sha256":"other","xyz":[[0,0,0],[1,0,0],[2,0,0]]}')
    assert editor.read_track(local/s['local_file']) is None
    meta = record.catalog()['maps'][0]
    meta['sha256'] = hashlib.sha256(b"bad transfer").hexdigest()
    with pytest.raises(RuntimeError):
        r._download(['download',meta['id']],meta)
    r.session.cleanup()


def test_body_preview_sloped_ground_and_storey_isolation():
    x, y = np.mgrid[0:8:.10, -1:1:.10].reshape(2, -1)
    floor = np.c_[x, y, -.56-.21*x]
    hits = floor[::20] + [0., 0., .45]
    points = np.vstack((floor, hits, floor+[0., 0., 2.8]))
    original = points.copy()
    path = np.arange(0., 8., .25)
    poses = np.c_[path, path*0, -.21*path]
    plan = editor.floor_preview(points, -.05)
    preview = editor.body_preview(points, plan, poses, True)
    assert preview['relative'] and abs(preview['start_ground']+.56)<.02
    assert preview['ground'] and len(preview['hits'])==len(hits)
    assert np.array_equal(original, points)
    for track, single in [(poses, False), (None, True),
                          (np.vstack([poses, poses+[0,0,3]]), True)]:
        fixed = editor.body_preview(points, plan, track, single)
        assert not fixed['relative'] and 'track' not in fixed
