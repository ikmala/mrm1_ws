#!/usr/bin/env python3
"""Uji bangku rantai terjaga di ROBOT NYATA, RODA DIANGKAT (docs/prosedur_uji_robot.md).  Dijalankan DI JETSON.

Rantai yang diuji: emulasi Nav2 (/cmd_vel_nav_out) -> nav_cmd_guard (instans uji, require_amcl=false) -> /auto/guarded_cmd -> teleop_tcp_client (PRODUKSI)
-> /cmd_vel -> driver motor.  Kecepatan perintah DIKUNCI 0,10 m/s di kode ini (tidak ada parameter untuk menaikkannya).

PENGAMAN (semua wajib):
  * Tanpa --confirm-wheels-lifted skrip menolak mengirim gerak.  --dry-run tidak pernah ARM dan tidak mengirim perintah gerak.
  * Instans penjaga uji harus berjalan sendiri (layanan mrm1-nav-guard dihentikan dulu; lihat docs/prosedur_uji_robot.md).
  * Selalu berakhir dengan STOP dan menghentikan emulasi Nav2, juga saat galat atau Ctrl-C.

    python3 -m mrm1_mobile ... (bukan modul): jalankan di Jetson dengan lingkungan ros_auto.sh
    python3 tools/robot_bench.py --dry-run
    python3 tools/robot_bench.py --run A,B,C,D --confirm-wheels-lifted
Skenario: E putar di tempat +90 lalu -90 derajat (0,30 rad/s, loop tertutup dari yaw odometri) | A nominal + STOP | B detak jantung hilang | C perintah Nav2 berhenti (HOLD) | D penerbit /cmd_vel liar muncul saat ACTIVE.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time

SPEED = 0.10                    # m/s, DIKUNCI
SCENARIOS = ('A', 'B', 'C', 'D', 'E', 'F')
STRAIGHT_TARGET_M = 1.0         # skenario F: maju sampai odometri mencapai jarak ini (kecepatan tetap SPEED)
STRAIGHT_CAP_M = 1.2            # batas keras skenario F
ROT_SPEED = 0.30                # rad/s, DIKUNCI (batas penjaga 0,8)
ROT_TARGET_DEG = 90.0
ROT_ABORT_DEG = 105.0           # putaran melebihi ini -> hentikan
FLOOR_SCENARIOS = ('A', 'C', 'E', 'F')    # di lantai: B (detak hilang) dan D (penerbit liar) hanya dengan roda diangkat
FLOOR_CAP_M = 0.5               # batas jarak odometri per uji di lantai; terlewati -> perintah gerak dihentikan


def _import_ros():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    return rclpy, Twist, Odometry, QoSProfile, ReliabilityPolicy, String


class Bench:
    def __init__(self):
        rclpy, Twist, Odometry, QoSProfile, ReliabilityPolicy, String = _import_ros()
        self.rclpy, self.Twist, self.String = rclpy, Twist, String
        rclpy.init(domain_id=0)
        self.node = rclpy.create_node('operator_bench')
        self.p_op = self.node.create_publisher(String, '/auto/operator', 10)
        self.p_nav = self.node.create_publisher(Twist, '/cmd_vel_nav_out', 10)
        self.node.create_subscription(String, '/auto/guard_state', self._state, 10)
        self.node.create_subscription(Twist, '/cmd_vel', self._motor, 10)
        self.node.create_subscription(Odometry, '/odom', self._odom, QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=5))
        self.state, self.motor, self.odom_xy, self.path = {}, (0.0, 0.0, 0.0), None, 0.0
        self.floor, self.path0, self.capped, self.cap_m = False, 0.0, False, FLOOR_CAP_M
        self.yaw, self.yaw_prev, self.rot_mode, self.nav_ang = 0.0, None, False, 0.0
        self.session, self.counter, self.hb_on, self.nav_on = 'bench-%d' % int(time.time()), 0, False, False
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        threading.Thread(target=self._loop, daemon=True).start()

    def _state(self, m):
        try:
            self.state = json.loads(m.data)
        except ValueError:
            pass

    def _motor(self, m):
        self.motor = (m.linear.x, m.angular.z, time.monotonic())

    def _odom(self, m):
        q = m.pose.pose.orientation
        yaw_now = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.yaw_prev is not None:
            d = math.atan2(math.sin(yaw_now - self.yaw_prev), math.cos(yaw_now - self.yaw_prev))      # tanpa lompatan +-pi
            self.yaw += d
        self.yaw_prev = yaw_now
        xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        if self.odom_xy is not None:
            self.path += math.hypot(xy[0] - self.odom_xy[0], xy[1] - self.odom_xy[1])
        self.odom_xy = xy

    def _loop(self):
        n = 0
        while True:
            if self.floor and self.nav_on and self.path - self.path0 > self.cap_m:
                self.nav_on, self.capped = False, True            # batas jarak lantai tercapai: berhenti mengirim gerak
                self.op(type='stop')
            if self.nav_on:
                t = self.Twist()
                t.linear.x = 0.0 if self.rot_mode else SPEED
                t.angular.z = self.nav_ang if self.rot_mode else 0.0
                self.p_nav.publish(t)
            if self.hb_on and n % 5 == 0:
                self.counter += 1
                self.op(type='heartbeat', session=self.session, counter=self.counter)
            n += 1
            time.sleep(0.1)

    def op(self, **kw):
        self.p_op.publish(self.String(data=json.dumps(kw)))

    def yaw_ref_deg(self):
        return math.degrees(self.yaw - getattr(self, 'yaw_ref', 0.0))

    def gst(self):
        return self.state.get('state')

    def motor_lin(self):
        return self.motor[0] if time.monotonic() - self.motor[2] < 0.5 else 0.0

    def wait(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if until and until():
                return True
            time.sleep(0.02)
        return bool(until and until())

    def safe_stop(self):
        self.nav_on = False
        for _ in range(3):
            self.op(type='stop')
            time.sleep(0.1)

    def prepare(self):
        self.safe_stop()
        self.path0, self.capped = self.path, False
        self.hb_on = True
        self.op(type='disarm')
        self.wait(2.0)
        for _ in range(5):
            self.op(type='arm')
            if self.wait(2.0, lambda: self.gst() == 'ARMED'):
                return True
        return False

    def cruise(self):
        self.nav_on = True
        return self.wait(6.0, lambda: self.motor_lin() >= 0.9 * SPEED and self.gst() == 'ACTIVE')


def report(name, ok, text):
    print('[%s] %s: %s' % ('LULUS' if ok else 'GAGAL', name, text), flush=True)
    return ok


def fault_scenario(b, label, expect, max_s, fault):
    if not b.prepare():
        return report(label, False, 'ARM gagal: %s' % b.state.get('reason'))
    if not b.cruise():
        return report(label, False, 'tidak mencapai kecepatan: state=%s motor=%.3f' % (b.gst(), b.motor_lin()))
    b.wait(1.5)
    p0, t0, v0 = b.path, time.monotonic(), b.motor_lin()
    fault()
    got = b.wait(max_s, lambda: b.gst() == expect)
    reason = b.state.get('reason')                    # dibaca SEBELUM STOP supaya alasan aslinya terlihat
    t_state = time.monotonic() - t0
    zero = b.wait(max_s, lambda: b.motor_lin() == 0.0)
    t_zero = time.monotonic() - t0
    b.wait(1.0)
    dist = b.path - p0
    b.safe_stop()
    return report(label, got and zero, 'v sebelum %.3f, state %s setelah %.2f s, /cmd_vel nol setelah %.2f s, odometri roda %.2f m, alasan "%s"'
                  % (v0, expect, t_state, t_zero, dist, reason))


def scenario_a(b):
    if not (b.prepare() and b.cruise()):
        return report('A nominal + STOP', False, 'tidak siap: state=%s alasan=%s' % (b.gst(), b.state.get('reason')))
    b.wait(3.0)
    vmax, t0 = b.motor_lin(), time.monotonic()
    b.safe_stop()
    zero = b.wait(2.0, lambda: b.motor_lin() == 0.0)
    return report('A nominal + STOP', zero and b.gst() == 'DISARMED' and 0.08 <= vmax <= 0.12,
                  'v jelajah %.3f, STOP -> /cmd_vel nol dalam %.2f s, state %s' % (vmax, time.monotonic() - t0, b.gst()))


def rotate_to(b, target_deg, label):
    """Putar (loop tertutup) sampai yaw relatif = target_deg; kembalikan (yaw akhir deg, alasan henti)."""
    sign = 1.0 if target_deg >= b.yaw_ref_deg() else -1.0
    t0 = time.monotonic()
    b.rot_mode, b.nav_ang, b.nav_on = True, sign * ROT_SPEED, True
    reason = 'waktu habis'
    while time.monotonic() - t0 < 20.0:
        rel = b.yaw_ref_deg()
        if abs(rel) > ROT_ABORT_DEG:
            reason = 'ABORT putaran melebihi %.0f derajat' % ROT_ABORT_DEG
            break
        if b.gst() not in ('ACTIVE', 'ARMED', None) and time.monotonic() - t0 > 1.0:
            reason = 'penjaga %s: %s' % (b.gst(), b.state.get('reason'))
            break
        if (target_deg - rel) * sign <= 3.0:                    # berhenti 3 derajat lebih awal (roda masih meluncur)
            reason = 'target tercapai'
            break
        time.sleep(0.02)
    b.nav_ang = 0.0                                               # tetap kirim perintah NOL (bukan diam) supaya penjaga tidak menganggap perintah Nav2 basi
    b.wait(1.5)                                                   # biarkan meluncur berhenti
    return b.yaw_ref_deg(), reason


def scenario_e(b):
    label = 'E putar di tempat +90 lalu kembali'
    if not b.prepare():
        return report(label, False, 'ARM gagal: %s' % b.state.get('reason'))
    b.yaw_ref = b.yaw
    p0 = b.path
    first, why1 = rotate_to(b, ROT_TARGET_DEG, 'maju')
    b.wait(1.0)
    second, why2 = rotate_to(b, 0.0, 'kembali')
    drift = b.path - p0
    b.nav_on = False
    b.rot_mode = False
    b.safe_stop()
    ok = why1 == 'target tercapai' and why2 == 'target tercapai' and abs(first - ROT_TARGET_DEG) <= 10 and abs(second) <= 10
    return report(label, ok, 'putar +90: akhir %.1f derajat (%s); kembali: akhir %.1f derajat dari awal (%s); geser posisi odometri %.2f m'
                  % (first, why1, second, why2, drift))


def scenario_f(b):
    label = 'F maju lurus %.1f m' % STRAIGHT_TARGET_M
    b.cap_m = STRAIGHT_CAP_M
    if not b.prepare():
        return report(label, False, 'ARM gagal: %s' % b.state.get('reason'))
    start_xy, p0, t0 = b.odom_xy, b.path, time.monotonic()
    b.rot_mode, b.nav_on = False, True
    why = 'waktu habis'
    samples, last_s = [], 0.0
    while time.monotonic() - t0 < 30.0:
        if time.monotonic() - t0 - last_s >= 1.0:
            last_s = time.monotonic() - t0
            samples.append('t=%.0f s: jalur %.2f m, perintah %.3f, keluaran %.3f, motor %.3f, depan %s m' % (
                last_s, b.path - p0, b.state.get('in_linear', float('nan')) if isinstance(b.state.get('in_linear'), (int, float)) else float('nan'),
                b.state.get('out_linear', float('nan')), b.motor_lin(), (b.state.get('scan_min_m') or {}).get('front')))
        if b.capped:
            why = 'ABORT batas %.1f m' % STRAIGHT_CAP_M
            break
        if b.gst() not in ('ACTIVE', 'ARMED', None) and time.monotonic() - t0 > 1.0:
            why = 'penjaga %s: %s' % (b.gst(), b.state.get('reason'))
            break
        if b.path - p0 >= STRAIGHT_TARGET_M - 0.03:               # 3 cm lebih awal: roda masih meluncur
            why = 'target tercapai'
            break
        time.sleep(0.02)
    b.nav_ang = 0.0
    b.rot_mode = True                                              # kirim perintah NOL (bukan diam) selama meluncur berhenti
    b.wait(2.5)
    b.nav_on = False
    b.rot_mode = False
    end_xy = b.odom_xy
    path = b.path - p0
    straight = math.hypot(end_xy[0] - start_xy[0], end_xy[1] - start_xy[1])
    b.safe_stop()
    b.cap_m = FLOOR_CAP_M
    for line in samples[:: max(1, len(samples) // 12)]:
        print('   ', line, flush=True)
    return report(label, why == 'target tercapai', 'odometri: lintasan %.3f m, jarak lurus %.3f m (%s); UKUR dengan meteran lalu bandingkan' % (path, straight, why))


def scenario_b(b):
    return fault_scenario(b, 'B detak jantung hilang', 'TRIPPED', 8.0, lambda: setattr(b, 'hb_on', False))


def scenario_c(b):
    return fault_scenario(b, 'C perintah Nav2 berhenti', 'HOLD', 3.0, lambda: setattr(b, 'nav_on', False))


ROGUE = ("import rclpy,time\nfrom geometry_msgs.msg import Twist\nrclpy.init(domain_id=0)\nn=rclpy.create_node('rogue_pub')\nn.create_publisher(Twist,'/cmd_vel',10)\n"
         "e=time.time()+60\nwhile time.time()<e:\n    rclpy.spin_once(n,timeout_sec=0.2)\n")


def scenario_d(b):
    holder = []

    def fault():
        holder.append(subprocess.Popen([sys.executable, '-c', ROGUE], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    try:
        return fault_scenario(b, 'D penerbit /cmd_vel liar saat ACTIVE', 'TRIPPED', 5.0, fault)
    finally:
        for p in holder:
            p.kill()


def dry_run(b):
    """Hanya membaca dan mengirim detak jantung; TIDAK pernah ARM.  Mengembalikan True hanya bila SEMUA pemeriksaan lulus."""
    b.wait(3.0)
    results = [report('dry-run: penjaga melapor', b.gst() is not None, 'state=%s, penerbit /cmd_vel menurut penjaga=%s' % (b.gst(), b.state.get('cmd_vel_publishers')))]
    results.append(report('dry-run: penjaga DISARMED dan keluaran nol', b.gst() == 'DISARMED' and b.state.get('out_linear', 1) == 0.0, 'out_linear=%s' % b.state.get('out_linear')))
    b.hb_on = True
    b.wait(3.0)
    age = b.state.get('heartbeat_age_s')
    results.append(report('dry-run: detak jantung diterima penjaga', age is not None and age < 1.5, 'umur detak=%s s' % age))     # 0.0 s adalah nilai SAH
    b.hb_on = False
    return all(results)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true', help='tidak pernah ARM dan tidak mengirim perintah gerak')
    ap.add_argument('--run', default='', help='skenario dipisah koma: %s' % ','.join(SCENARIOS))
    ap.add_argument('--floor', action='store_true', help='uji di LANTAI: hanya skenario A,C; jarak dibatasi %.1f m' % FLOOR_CAP_M)
    ap.add_argument('--confirm-floor-clear', action='store_true', help='WAJIB untuk --floor: ruang kosong >= 2 m di depan, orang di dekat robot, tombol stop fisik terjangkau')
    ap.add_argument('--confirm-wheels-lifted', action='store_true', help='WAJIB untuk --run: roda/track terangkat bebas, orang di dekat robot, tombol stop fisik terjangkau')
    args = ap.parse_args()
    if not args.dry_run and not args.run:
        ap.error('pilih --dry-run atau --run')
    chosen = [s for s in args.run.split(',') if s]
    if any(s not in SCENARIOS for s in chosen):
        ap.error('skenario tidak dikenal; pilih dari %s' % ','.join(SCENARIOS))
    if args.floor:
        if any(s not in FLOOR_SCENARIOS for s in chosen):
            ap.error('mode --floor hanya mengizinkan skenario %s' % ','.join(FLOOR_SCENARIOS))
        if chosen and not args.confirm_floor_clear:
            sys.exit('DITOLAK: --floor menggerakkan robot di lantai. Tambahkan --confirm-floor-clear HANYA bila ruang >= 2 m kosong, ada orang di robot, dan tombol stop fisik terjangkau.')
    elif chosen and not args.confirm_wheels_lifted:
        sys.exit('DITOLAK: --run menggerakkan motor. Tambahkan --confirm-wheels-lifted HANYA bila roda terangkat, ada orang di dekat robot, dan tombol stop fisik terjangkau.')
    b = Bench()
    b.floor = args.floor
    time.sleep(2.0)
    results = []
    try:
        if args.dry_run:
            results.append(dry_run(b))
        for s in chosen:
            print('--- skenario %s ---' % s, flush=True)
            results.append({'A': scenario_a, 'B': scenario_b, 'C': scenario_c, 'D': scenario_d, 'E': scenario_e, 'F': scenario_f}[s](b))
    finally:
        b.safe_stop()
        b.hb_on = False
    print('RINGKASAN: %d/%d lulus' % (sum(results), len(results)), flush=True)
    return 0 if all(results) else 1


if __name__ == '__main__':
    code = main()
    sys.stdout.flush()
    os._exit(code)                      # keluar tanpa membongkar thread rclpy (menghindari 'core dumped' saat teardown)
