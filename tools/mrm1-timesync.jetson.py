#!/usr/bin/env python3
"""Sinkronisasi jam Jetson dari laptop. Laptop = SATU-SATUNYA acuan jam Jetson.

Data Jetson (odom, scan, TF, kamera) dipakai Nav2/AMCL di laptop, jadi yang penting adalah jam KEDUA
mesin sama, bukan jam Jetson benar menurut internet. systemd-timesyncd di Jetson harus dimatikan
(`systemctl disable --now systemd-timesyncd`); kalau tidak, keduanya saling menimpa.

Riwayat:
- 13 Nov 2026: dua acuan (laptop vs NTP internet Jetson) saling menimpa +7 jam -> restart layanan
  tiap ~1 menit. Lalu selisih kecil ~120 ms (di bawah ambang lama 1,5 s) membuat stempel odom
  "dari masa depan": costmap Nav2 gagal TF base_footprint->map, AMCL di-restart watchdog dan pose
  awal operator hilang. Sekarang: 5 sampel, RTT terkecil, koreksi bila |selisih| > 20 ms.
- Restart layanan robot hanya untuk lonjakan >= 30 s dan paling sering sekali per 10 menit.
  --wait : dipakai sebelum layanan robot start; mencoba sampai 90 detik lalu lanjut apa pun hasilnya."""
import json, subprocess, sys, time, urllib.request

# Urutan: LAN kabel robot dulu; bila laptop TIDAK di LAN itu (mis. di WiFi/greenhouse) pakai alamat Tailscale laptop.  2026-11-23: dengan hanya LAN, sinkron
# gagal diam-diam saat laptop di WiFi dan jam Jetson melenceng 0,6 s -> Nav2 'Transform data too old' dan goal 'tercapai' palsu.
# (Catatan 13 Nov: 100.65.166.116 sempat direbut perangkat Tailscale lain; kini laptop 'ais', dan hanya dicoba SESUDAH LAN gagal.)
HOSTS = ['192.168.198.190', '100.65.166.116']
PORT = 51005
SAMPLES = 5
FINE_STEP, COARSE_STEP, MAX_RTT_FINE = 0.02, 1.5, 0.03
RESTART_MIN, INTERVAL, RESTART_COOLDOWN = 30.0, 30, 600.0
SERVICES = ['mrm1-mobile-sensors', 'mrm1-arm-driver', 'mrm1-telemetry-sender', 'mrm1-teleop-tcp-client',
            'mrm1-camera-zenoh', 'mrm1-web-gateway', 'mrm1-arm-tcp-client']
_last_restart = -RESTART_COOLDOWN


def measure(host):
    """Return (offset, rtt) dengan RTT terkecil dari beberapa sampel; offset = laptop - Jetson."""
    best = None
    for _ in range(SAMPLES):
        t0 = time.time()
        data = json.load(urllib.request.urlopen(f'http://{host}:{PORT}/time', timeout=2))
        t1 = time.time()
        sample = (float(data['epoch']) - (t0 + t1) / 2, t1 - t0)
        if best is None or sample[1] < best[1]:
            best = sample
    return best


def fetch():
    for host in HOSTS:
        try:
            offset, rtt = measure(host)
            return offset, rtt, host
        except Exception:  # noqa: BLE001 - coba alamat berikutnya
            continue
    return None, None, None


def step(offset):
    try:
        time.clock_settime(time.CLOCK_REALTIME, time.time() + offset)
    except (AttributeError, OSError):
        subprocess.run(['date', '-u', '-s', f'@{time.time() + offset:.3f}'], check=False,
                       stdout=subprocess.DEVNULL)


def sync(allow_restart):
    global _last_restart
    offset, rtt, host = fetch()
    if offset is None:
        return False
    # Galat taksiran selisih ~ rtt/2: koreksi bila selisih melebihi rtt (bukan lompat ke 1,5 s saat rtt > 30 ms; itu membiarkan selisih 0,1-1,5 s).
    threshold = min(COARSE_STEP, max(FINE_STEP, rtt))
    if abs(offset) < threshold:
        return True
    step(offset)
    if abs(offset) >= COARSE_STEP:
        subprocess.run(['hwclock', '-w'], check=False)
    print(f'jam disetel dari {host}: selisih {offset * 1000:+.0f} ms (rtt {rtt * 1000:.1f} ms)', flush=True)
    if allow_restart and abs(offset) >= RESTART_MIN:
        if time.monotonic() - _last_restart >= RESTART_COOLDOWN:
            _last_restart = time.monotonic()
            for name in SERVICES:
                subprocess.run(["systemctl", "try-restart", name], check=False)
            print('layanan robot dimulai ulang karena lonjakan jam', flush=True)
        else:
            print('lonjakan jam berulang; restart layanan ditunda (cooldown 10 menit)', flush=True)
    return True


if __name__ == '__main__':
    if '--wait' in sys.argv:
        end = time.time() + 90
        while time.time() < end and not sync(False):
            time.sleep(3)
        sys.exit(0)
    while True:
        sync(True)
        time.sleep(INTERVAL)
