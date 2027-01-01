#!/usr/bin/env python3
"""Build a source-only M20 release and deploy it through the console's Wi-Fi transport."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "UI/server"))
import desktop


def build_release(dest, options):
    # Only versioned sources. Never package the user's data, auth state or build tree.
    tracked = subprocess.check_output(
        ["git", "ls-files", "-z", "--", "LICENSE", "NOTICE", "UI/server", "UI/web",
         "m20", "pct", "scan_planner", "deploy/gos", "deploy/docker"], cwd=ROOT)
    names = [Path(os.fsdecode(f)) for f in tracked.split(b"\0") if f]
    for name in ("deploy/gos/apply.sh", "m20/launch/navigation.launch.py", "UI/web/map_route_editor.html",
                 "scan_planner/plan_manage/CMakeLists.txt", "pct/preprocess/build_gos.sh"):
        if Path(name) not in names:
            raise RuntimeError(f"缺少受 Git 管理的文件 {name}")
    win = not options.source and os.name == 'posix' and str(ROOT).startswith('/mnt/')
    with tempfile.TemporaryDirectory(dir=ROOT/"deploy" if win else None) as tmp:
        mapper = Path(tmp) / "mapper.tar.gz"
        cmd = [sys.executable, str(ROOT/"slam/prepare_bundle.py"), "--out", str(mapper)]
        if win:
            cmd.append("--windows-network")
        for name in ("source", "debs"):
            value = getattr(options, name)
            if value:
                cmd += ["--"+name, str(value.resolve())]
        subprocess.run(cmd, check=True)
        with dest.open("xb") as out, tarfile.open(fileobj=out, mode="w:gz") as tar:
            for name in names:
                source = ROOT/name
                if (not source.is_file() or source.is_symlink() or not source.resolve().is_relative_to(ROOT)
                        or name.suffix in (".db3", ".pcd", ".mcap", ".bag", ".pyc")):
                    raise ValueError(f"非法部署文件 {name}")
                tar.add(source, arcname="nav/"+str(name), recursive=False)
            tar.add(mapper, arcname=mapper.name)
    print(f"部署包 {dest} ({dest.stat().st_size/1048576:.1f} MiB)")


def trust(client, target):
    host = target.split("@")[-1]
    def known():
        return subprocess.run(["ssh-keygen", "-F", host], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL).returncode == 0
    if known():
        return
    print(f"首次连接 {host}，请核对 SSH 主机指纹。此步只登记指纹。")
    ssh = client._ssh(nos=True)
    ssh[ssh.index("StrictHostKeyChecking=yes")] = "StrictHostKeyChecking=ask"
    subprocess.run(ssh + ["-o", "PreferredAuthentications=none", target, "true"], timeout=120,
                   stderr=subprocess.PIPE)
    if not known():
        raise RuntimeError(f"{host} 尚未登记指纹，请检查 Wi-Fi 和 SSH。")


def send_release(bundle, image):
    client = desktop.DesktopRecorder(ROOT)
    try:
        for target in (desktop.DEST, desktop.NOS):
            trust(client, target)
        secret = desktop.vault("read") or desktop.credential()
        env = dict(os.environ, SSH_ASKPASS=str(desktop.HERE/"askpass.sh"), SSH_ASKPASS_REQUIRE="force",
                   DISPLAY=":0", M20_RECORDER_LOGIN=secret)

        def ssh(command, **kwargs):
            return subprocess.run(client._ssh()+[desktop.DEST, command], check=True, env=env, **kwargs)

        stage = ssh('umask 077 && mktemp -d "$HOME/.m20-install.XXXXXXXX"',
                    stdout=subprocess.PIPE, stdin=subprocess.DEVNULL).stdout.decode().strip()
        if not re.fullmatch(r"/home/user/\.m20-install\.[A-Za-z0-9]{8}", stage):
            raise RuntimeError("GOS 返回了无效的临时目录。")
        try:
            for path, name in [(bundle, "release.tar.gz"), (image, "image.tar.gz"),
                               (ROOT/"deploy/gos/apply.sh", "apply.sh")]:
                if path is None:
                    continue
                print(f"上传 {name}")
                with path.open("rb") as f:
                    ssh(f"cat > {stage}/{name}", stdin=f)
            sha = hashlib.sha256(bundle.read_bytes()).hexdigest()
            ssh(shlex.join(["sudo", "-S", "-p", "", "bash", stage+"/apply.sh", sha]),
                input=(secret+"\n").encode())
        finally:
            ssh(f"cd {stage} && rm -f -- apply.sh release.tar.gz image.tar.gz && rmdir {stage}")
    finally:
        client._close()
        client.session.cleanup()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, help="Local BIEVR-LIO Git checkout")
    parser.add_argument("--debs", type=Path, help="Offline ARM64 dependencies")
    parser.add_argument("--image", type=Path, help="Optional ARM64 Docker image tar.gz")
    parser.add_argument("--pack-only", type=Path, metavar="NEW_TAR_GZ", help="No network connection to the robot")
    args = parser.parse_args()
    if args.pack_only and args.image:
        parser.error("Docker images are transferred separately during deployment")
    with tempfile.TemporaryDirectory() as folder:
        path = args.pack_only or Path(folder)/"release.tar.gz"
        build_release(path, args)
        if not args.pack_only:
            send_release(path, args.image)


if __name__ == "__main__":
    main()
