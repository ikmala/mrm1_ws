#!/usr/bin/env python3
"""Tarik capture misi dari Jetson ke laptop untuk analisis (YOLO, semantic).  docs/mesin_misi_jetson.md.

    python3 tools/pull_captures.py NAMA_MISI                       # tarik + verifikasi + buat cloud.ply
    python3 tools/pull_captures.py NAMA_MISI --bwlimit 4000        # batasi ~4 MB/s (KB/s)
    python3 tools/pull_captures.py NAMA_MISI --purge-remote-verified   # hapus di Jetson HANYA frame yang terverifikasi utuh di laptop

Sifat: idempoten dan bisa dilanjutkan (rsync --partial); tiap frame diverifikasi dengan MANIFEST.json (sha256); frame yang rusak diambil ulang SEKALI
dan bila masih rusak DILAPORKAN (tidak diam-diam diterima); cloud.ply dibuat di laptop dengan algoritme yang sama dengan plant_scan.
Tidak pernah menghapus apa pun di Jetson tanpa --purge-remote-verified.
"""
import argparse
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import time

sys.path.insert(0, os.path.expanduser('~/mrm1_ws/src/mrm1_mobile'))
from mrm1_mobile import capture_store as cs  # noqa: E402

DEFAULT_SOURCE = 'mrm1@100.124.25.87:~/mrm1_data/captures'
DEFAULT_DEST = os.path.expanduser('~/mrm1_ws/captures')


def is_remote(spec):
    return bool(re.match(r'^[^/]+@[^:]+:', spec)) or bool(re.match(r'^[A-Za-z0-9.-]+:', spec) and not spec.startswith('/'))


def rsync(source, dest, bwlimit=0, checksum=False, runner=subprocess.run):
    """rsync satu arah.  Kembalikan (ok, keluaran).  Folder .tmp (frame setengah jadi) tidak ikut."""
    cmd = ['rsync', '-a', '--partial', '--stats', '--exclude', '.*.tmp', '--exclude', '.*']
    if bwlimit:
        cmd += ['--bwlimit', str(int(bwlimit))]
    if checksum:
        cmd += ['--checksum']
    if is_remote(source):
        cmd += ['-e', 'ssh -o BatchMode=yes -o ConnectTimeout=15']
    cmd += [source.rstrip('/') + '/', dest.rstrip('/') + '/']
    proc = runner(cmd, capture_output=True, text=True)
    return proc.returncode == 0, (proc.stdout + proc.stderr)


def bytes_transferred(output):
    m = re.search(r'Total transferred file size: ([\d,]+) bytes', output)
    return int(m.group(1).replace(',', '')) if m else 0


def verify_tree(root, mission):
    """[(plant, folder, [masalah])] untuk SEMUA frame misi; frame tanpa MANIFEST dihitung bermasalah."""
    return [(plant, folder, cs.verify_manifest(folder)) for plant, folder in cs.list_frames(root, mission)]


def ensure_clouds(root, mission):
    made = 0
    for _, folder in cs.list_frames(root, mission):
        if not os.path.isfile(os.path.join(folder, 'cloud.ply')) and os.path.isfile(os.path.join(folder, 'depth_m.npy')):
            cs.make_cloud(folder)
            made += 1
    return made


def pull(mission, source_root, dest_root, bwlimit=0, make_clouds=True, runner=subprocess.run):
    """Tarik, verifikasi, ambil ulang yang rusak sekali, buat cloud.  Kembalikan laporan (dict)."""
    cs.safe_name(mission)
    src = source_root.rstrip('/') + '/' + mission
    dst = os.path.join(dest_root, mission)
    os.makedirs(dst, exist_ok=True)
    t0 = time.time()
    ok, out = rsync(src, dst, bwlimit, runner=runner)
    if not ok:
        return dict(ok=False, mission=mission, error='rsync gagal: ' + out.strip().splitlines()[-1][:200] if out.strip() else 'rsync gagal')
    moved = bytes_transferred(out)
    results = verify_tree(dest_root, mission)
    bad = [(p, f, pr) for p, f, pr in results if pr]
    refetched = 0
    if bad:                                                           # ambil ulang dengan --checksum sekali
        for _, folder, _ in bad:
            shutil.rmtree(folder, ignore_errors=True)
        ok2, out2 = rsync(src, dst, bwlimit, checksum=True, runner=runner)
        moved += bytes_transferred(out2)
        refetched = len(bad)
        results = verify_tree(dest_root, mission)
        bad = [(p, f, pr) for p, f, pr in results if pr]
    clouds = ensure_clouds(dest_root, mission) if make_clouds else 0
    report = dict(ok=not bad, mission=mission, source=src, dest=dst, frames=len(results), frames_ok=len(results) - len(bad), refetched=refetched,
                  unrecoverable=[dict(plant=p, folder=f, problems=pr) for p, f, pr in bad], bytes=moved, clouds_made=clouds, seconds=round(time.time() - t0, 1),
                  verified_at=time.time())
    with open(os.path.join(dst, 'TRANSFER.json'), 'w') as handle:
        json.dump(report, handle, indent=1)
    return report


def purge_remote(mission, source_root, dest_root, report, runner=subprocess.run):
    """Hapus di Jetson HANYA frame yang terverifikasi utuh di laptop.  Menolak bila ada frame bermasalah.  Kembalikan (jumlah dihapus, galat)."""
    if not report.get('ok') or report.get('unrecoverable'):
        return 0, 'ada frame yang tidak terverifikasi; tidak ada yang dihapus'
    removed = 0
    spec_host, _, root_path = source_root.partition(':') if is_remote(source_root) else ('', '', source_root)
    for plant, folder in cs.list_frames(dest_root, mission):
        if cs.verify_manifest(folder):
            continue
        frame = os.path.basename(folder)
        cs.safe_name(plant)
        cs.safe_name(frame)
        target = '%s/%s/%s/%s' % (root_path.rstrip('/'), mission, plant, frame)
        if spec_host:
            proc = runner(['ssh', '-o', 'BatchMode=yes', spec_host, 'rm -rf -- ' + _remote_quote(target)], capture_output=True, text=True)
            if proc.returncode != 0:
                return removed, 'penghapusan gagal: ' + proc.stderr.strip()[:200]
        else:
            shutil.rmtree(target, ignore_errors=False)
        removed += 1
    return removed, None


def _remote_quote(path):
    """Kutip jalur untuk shell jauh sambil mempertahankan ~ di awal agar diperluas."""
    if path.startswith('~/'):
        return '~/' + shlex.quote(path[2:])
    return shlex.quote(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('mission')
    ap.add_argument('--source', default=DEFAULT_SOURCE)
    ap.add_argument('--dest', default=DEFAULT_DEST)
    ap.add_argument('--bwlimit', type=int, default=0, help='KB/s (0 = tanpa batas)')
    ap.add_argument('--no-cloud', action='store_true')
    ap.add_argument('--purge-remote-verified', action='store_true')
    args = ap.parse_args()
    report = pull(args.mission, args.source, args.dest, args.bwlimit, not args.no_cloud)
    if 'error' in report:
        print('GAGAL:', report['error'])
        return 2
    print('frame: %d (utuh %d), diambil ulang %d, %.1f MB dipindah, cloud dibuat %d, %.0f s -> %s' % (
        report['frames'], report['frames_ok'], report['refetched'], report['bytes'] / 1e6, report['clouds_made'], report['seconds'], report['dest']))
    for item in report['unrecoverable']:
        print('  RUSAK TAK TERPULIHKAN:', item['folder'], item['problems'])
    if args.purge_remote_verified:
        removed, error = purge_remote(args.mission, args.source, args.dest, report)
        print('dihapus di Jetson: %d frame%s' % (removed, '' if error is None else ' (' + error + ')'))
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
