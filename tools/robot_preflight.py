#!/usr/bin/env python3
"""Pemeriksaan kesiapan (preflight) robot sebelum uji gerak.  TIDAK menggerakkan apa pun: hanya membaca.

    python3 tools/robot_preflight.py            # dari laptop, lewat Tailscale
Keluaran: tabel GO / NO-GO.  Satu NO-GO pada butir yang bertanda [WAJIB] berarti uji gerak TIDAK boleh dimulai.
"""
import hashlib
import json
import os
import subprocess
import sys
import time

HOST = os.environ.get('MRM1_JETSON', 'mrm1@100.124.25.87')
MAP = os.path.expanduser('~/mrm1_ws/maps/peta_Greenhouse.yaml')

REMOTE = r'''
cd ~/mrm1_ws_auto && source ros_auto.sh >/dev/null 2>&1; source install/setup.bash
python3 - <<'PY'
import json, subprocess, time
def sh(cmd, timeout=15):
    try: return subprocess.run(['bash', '-lc', cmd], capture_output=True, text=True, timeout=timeout).stdout.strip()
    except Exception as e: return 'GALAT %s' % e
def echo(topic, field=None, accept=None, tries=4):
    # `ros2 topic echo --once` kadang kehilangan pesan saat penemuan; coba beberapa kali dan terima HANYA nilai yang valid.
    cmd = 'timeout 5 ros2 topic echo --once %s %s 2>/dev/null | head -1' % (topic, ('--field ' + field) if field else '')
    last = ''
    for _ in range(tries):
        last = sh(cmd)
        if last and 'lost' not in last and (accept is None or accept(last)):
            return last
    return last
r = {}
r['uptime'] = sh('uptime -p')
for s in ('mrm1-teleop-tcp-client', 'mrm1-telemetry-sender', 'mrm1-arm-tcp-client', 'mrm1-web-gateway', 'mrm1-nav-guard', 'mrm1-campus-firewall', 'mrm1-mobile-sensors', 'tailscaled', 'mrm1-camera-zenoh', 'mrm1-camera-local', 'mrm1-capture'):
    r['svc_' + s] = sh('systemctl is-active ' + s)
r['cmd_vel_publishers'] = sh("ros2 topic info /cmd_vel -v 2>/dev/null | awk '/Publisher count/{p=1} /Subscription count/{p=0} p && $1==\"Node\" && $2==\"name:\"{print $3}' | tr '\n' ' '")
r['cmd_vel_nilai'] = echo('/cmd_vel', 'linear.x', lambda v: v.replace('-', '').replace('.', '').isdigit())
r['manual_active'] = echo('/auto/manual_active', 'data', lambda v: v in ('True', 'False'))
r['guard'] = echo('/auto/guard_state', 'data', lambda v: v.startswith('{'))
r['nav2_proses'] = sh("ps -eo args | grep -E 'nav2_|cmd_relay|state_relay|cancel_relay' | grep -v grep | wc -l")
r['firewall_aturan'] = sh('sudo -n iptables -S INPUT 2>/dev/null | grep -c MRM1-CAMPUS') or '?'
r['geofence_md5_peta'] = sh('md5sum ~/mrm1_ws/maps/peta_Greenhouse.pgm | cut -d" " -f1')
r['geofence_json'] = sh('cat ~/mrm1_ws/maps/peta_Greenhouse_geofence.json 2>/dev/null')
r['disk_bebas_gb'] = sh("df -BG --output=avail / | tail -1 | tr -dc '0-9'")
r['wifi'] = sh("nmcli -t -f DEVICE,STATE dev | grep '^wl' | tr '\n' ' '")
r['internet_ms'] = sh("ping -c 2 -W 2 1.1.1.1 2>/dev/null | tail -1 | cut -d'/' -f5")
r['lidar_scan'] = sh('timeout 5 ros2 topic hz /scan 2>&1 | grep "average rate" | tail -1')
r['odom'] = sh('timeout 5 ros2 topic hz /odom 2>&1 | grep "average rate" | tail -1')
# Selisih jam Jetson-laptop DIKOMPENSASI RTT lewat fungsi ukur milik layanan sinkron jam (bukan membandingkan time.time() lewat SSH: latensi jaringan ikut terhitung dan angkanya palsu).
try:
    import runpy
    _ts = runpy.run_path('/usr/local/bin/mrm1-timesync.py', run_name='preflight')
    _best = None
    for _ in range(3):
        _o, _r, _h = _ts['fetch']()
        if _o is not None and (_best is None or _r < _best[1]):
            _best = (_o, _r, _h)
    r['jam'] = dict(offset=_best[0], rtt=_best[1], host=_best[2]) if _best else None
except Exception as exc:   # noqa: BLE001
    r['jam'] = dict(error=str(exc)[:80])
print(json.dumps(r))
PY
'''


def main():
    t0 = time.time()
    proc = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10', HOST, REMOTE], capture_output=True, text=True, timeout=120)
    lines = [ln for ln in proc.stdout.strip().splitlines() if ln.startswith('{')]
    if not lines:
        print('NO-GO: Jetson tidak terjangkau atau pemeriksaan gagal:', (proc.stderr.strip().splitlines() or ['?'])[-1])
        return 2
    r = json.loads(lines[-1])
    try:
        guard = json.loads(r['guard']) if r['guard'].startswith('{') else {}
    except ValueError:
        guard = {}
    try:
        geo = json.loads(r['geofence_json'])
    except ValueError:
        geo = {}
    local_md5 = hashlib.md5(open(MAP.replace('.yaml', '.pgm'), 'rb').read()).hexdigest()
    clock = r.get('jam')
    pubs = r['cmd_vel_publishers'].split()
    checks = []

    def add(name, ok, detail, must=True):
        checks.append((name, ok, detail, must))

    for s in ('mrm1-teleop-tcp-client', 'mrm1-nav-guard', 'mrm1-web-gateway', 'mrm1-mobile-sensors', 'mrm1-campus-firewall'):
        add('layanan %s aktif' % s, r['svc_' + s] == 'active', r['svc_' + s])
    for s in ('mrm1-telemetry-sender', 'mrm1-arm-tcp-client', 'tailscaled'):
        add('layanan %s aktif' % s, r['svc_' + s] == 'active', r['svc_' + s], must=False)
    add('tepat 1 penerbit /cmd_vel (teleop_tcp_client)', pubs == ['teleop_tcp_client'], ' '.join(pubs) or 'tidak ada')
    add('/cmd_vel bernilai nol', r['cmd_vel_nilai'] in ('0.0', '-0.0'), r['cmd_vel_nilai'] or 'tidak terbaca')
    add('kendali manual tidak aktif', r['manual_active'] == 'False', r['manual_active'] or 'tidak terbaca')
    add('penjaga melapor dan DISARMED', guard.get('state') == 'DISARMED', str(guard.get('state')))
    add('penjaga melihat tepat 1 penerbit /cmd_vel', guard.get('cmd_vel_publishers') == 1, str(guard.get('cmd_vel_publishers')))
    add('lidar /scan mengalir', 'average rate' in r['lidar_scan'], r['lidar_scan'] or 'tidak ada')
    add('odometri /odom mengalir', 'average rate' in r['odom'], r['odom'] or 'tidak ada')
    add('tidak ada sesi Nav2/relay tersisa', r['nav2_proses'] == '0', r['nav2_proses'] + ' proses', must=False)
    add('geofence disetujui operator', geo.get('reviewed') is True, 'reviewed=%s' % geo.get('reviewed'))
    add('geofence cocok dengan peta Jetson dan laptop', geo.get('map_md5') == r['geofence_md5_peta'] == local_md5, '%s / %s / %s' % (str(geo.get('map_md5'))[:6], r['geofence_md5_peta'][:6], local_md5[:6]))
    # WAJIB: selisih jam > ~0,1 s membuat Nav2 laptop melaporkan 'Reached the goal' PALSU (2026-11-23: +0,6 s, robot tidak bergerak).
    if clock and 'offset' in clock:
        add('jam Jetson-laptop selisih < 0,1 s (kompensasi RTT)', abs(clock['offset']) < 0.1,
            '%+.3f s (rtt %.0f ms, via %s)' % (clock['offset'], clock['rtt'] * 1000, clock['host']))
    else:
        add('jam Jetson-laptop selisih < 0,1 s (kompensasi RTT)', False, 'sinkron jam tidak bisa menjangkau laptop: %s' % ((clock or {}).get('error') or 'tidak ada jawaban'))
    add('WiFi Jetson tersambung', r['wifi'].count(':connected') >= 1, r['wifi'].strip(), must=False)
    camera_on = [n for n in ('mrm1-camera-zenoh', 'mrm1-camera-local') if r['svc_' + n] == 'active']
    add('kamera mati (tidak membebani CPU/link)', not camera_on, ('AKTIF: ' + ', '.join(camera_on)) if camera_on else 'mati', must=False)
    add('penyimpan capture lokal aktif', r['svc_mrm1-capture'] == 'active', r['svc_mrm1-capture'], must=False)
    add('ruang disk Jetson >= 10 GB', r['disk_bebas_gb'].isdigit() and int(r['disk_bebas_gb']) >= 10, r['disk_bebas_gb'] + ' GB', must=False)
    width = max(len(c[0]) for c in checks)
    nogo = 0
    for name, ok, detail, must in checks:
        mark = 'GO   ' if ok else ('NO-GO' if must else 'catatan')
        nogo += (not ok) and must
        print('%-8s %-*s  %s%s' % (mark, width, name, detail, '' if must else '  (tidak wajib)'))
    print('\nHASIL: %s  (%d butir wajib gagal; %.0f detik; Jetson %s)' % ('GO' if not nogo else 'NO-GO', nogo, time.time() - t0, r['uptime']))
    return 0 if not nogo else 1


if __name__ == '__main__':
    sys.exit(main())
