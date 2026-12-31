#!/usr/bin/env python3
"""Prepare the offline mapper source bundle on the laptop, without robot access."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request

HERE = Path(__file__).resolve().parent
UPSTREAM = 'https://github.com/ethz-asl/BIEVR-LIO.git'
REV = 'c604b70c762ac160ea89296c74f870d0b2287bfe'
PAYLOAD = ('build.sh gos.sh deps.sha256 m20.yaml capture.py record.py '
           'cyclonedds_m20.xml front.cpp graph.cpp graph.hpp cloud.hpp map_refine.hpp '
           'icp.hpp preview.hpp gravity.hpp gravity.patch test_gravity.cpp test_graph.py '
           'localize.cpp start_localizer.py').split()


def prepare(options, temp):
    repo = options.source or temp/'upstream'
    if not options.source:
        repo.mkdir()
        git = 'git.exe' if options.windows_network else 'git'
        subprocess.run([git,'init','-q'],cwd=repo,check=True)
        subprocess.run([git,'-c','http.version=HTTP/1.1','fetch','--depth=1',UPSTREAM,REV],
                       cwd=repo,check=True)
    tree = temp/'upstream.tar'
    subprocess.run(['git','-C',str(repo),'archive','--format=tar','--prefix=BIEVR-LIO/',
                    '-o',str(tree),REV,'BIEVR','config','interfaces/ros_common','LICENSE'],check=True)
    urls = dict(line.split() for line in (HERE/'deps.urls').read_text().splitlines())
    for line in (HERE/'deps.sha256').read_text().splitlines():
        digest, rel = line.split()
        dest = temp/rel
        dest.parent.mkdir(exist_ok=True)
        if options.debs:
            shutil.copyfile(options.debs/dest.name,dest)
        elif options.windows_network:
            print('Downloading via Windows',dest.name,flush=True)
            with dest.open('wb') as dst:
                subprocess.run(['curl.exe','--fail','--silent','--show-error','--location',
                                '--retry','2','--connect-timeout','15','--max-time','90',
                                urls[rel]],stdout=dst,check=True)
        else:
            print('Downloading',dest.name,flush=True)
            with urllib.request.urlopen(urls[rel],timeout=60) as src, dest.open('wb') as dst:
                shutil.copyfileobj(src,dst)
        if hashlib.sha256(dest.read_bytes()).hexdigest()!=digest:
            raise ValueError('Checksum mismatch: '+rel)
    out = temp/'m20-bievr-arm64.tar.gz'
    with tarfile.open(out,'w:gz') as bundle:
        with tarfile.open(tree,'r') as src:
            for entry in src:
                bundle.addfile(entry,src.extractfile(entry) if entry.isfile() else None)
        for name in PAYLOAD:
            bundle.add(HERE/name,arcname='mapper/'+name,recursive=False)
        bundle.add(temp/'deps',arcname='deps')
    with options.out.open('xb') as dst, out.open('rb') as src:
        shutil.copyfileobj(src,dst)
    print('Bundle:',options.out.resolve())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,help='Local upstream Git checkout containing the pinned commit')
    parser.add_argument('--debs',type=Path,help='Offline directory with packages named as in deps.sha256')
    parser.add_argument('--windows-network',action='store_true',
                        help='Run under WSL on a Windows drive, using git.exe and curl.exe for network access')
    parser.add_argument('--out',type=Path,default=Path('m20-bievr-arm64.tar.gz'))
    options=parser.parse_args()
    if options.out.exists():
        parser.error('Choose a new --out filename. Existing file will not be overwritten.')
    with tempfile.TemporaryDirectory(dir=options.out.resolve().parent if options.windows_network else None) as tmp:
        prepare(options,Path(tmp))
