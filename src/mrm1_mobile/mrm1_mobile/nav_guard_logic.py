"""Logika murni penjaga perintah Nav2 -> motor (docs/saluran_perintah_terjaga.md, tahap T0).

TIDAK mengimpor ROS, sehingga bisa diuji tanpa rclpy dan tanpa perangkat keras (pola yang sama dengan
`EdgeCommandGuard`).  Node ROS `nav_cmd_guard` (tahap berikutnya) hanya menyuapkan data ke kelas ini dan menerbitkan keluarannya.

Prinsip: GAGAL TERTUTUP.  Keluaran bukan nol hanya bila SEMUA syarat benar pada saat `step()` dipanggil.
Pelatuk BERAT (heartbeat, sensor basi, AMCL buruk, macet, penerbit ganda) mengunci keadaan TRIPPED sampai operator DISARM lalu ARM ulang.
Pelatuk RINGAN (perintah Nav2 basi, halangan lidar) hanya menahan (HOLD) dan boleh pulih sendiri.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

DISARMED, ARMED, ACTIVE, HOLD, TRIPPED = 'DISARMED', 'ARMED', 'ACTIVE', 'HOLD', 'TRIPPED'


@dataclass
class GuardConfig:
    # detak jantung operator (permintaan operator 2026-11-22: 5 s; respons bertahap setelah 2 s)
    heartbeat_slow_s: float = 2.0
    heartbeat_trip_s: float = 5.0
    slow_scale: float = 0.5
    # kesegaran data sensor lokal dan perintah Nav2
    scan_max_age_s: float = 0.5
    odom_max_age_s: float = 0.5
    nav_cmd_max_age_s: float = 0.5
    # kesehatan lokalisasi
    amcl_max_sd_xy_m: float = 0.30
    amcl_max_sd_yaw_deg: float = 15.0
    amcl_max_jump_m: float = 0.5
    require_amcl: bool = True          # False HANYA untuk uji bangku (roda diangkat): tanpa lokalisasi bermakna; ARM/TRIP tidak memeriksa AMCL
    # batas kecepatan dan percepatan (hanya percepatan dibatasi; pengereman langsung)
    max_forward: float = 0.25
    max_reverse: float = 0.10
    max_angular: float = 0.8
    max_accel: float = 0.3
    max_ang_accel: float = 1.0
    # pengaman lidar mandiri dari Nav2
    front_stop_m: float = 0.30
    rear_stop_m: float = 0.30
    side_stop_m: float = 0.25
    # macet: perintah ada tetapi odometri diam
    stuck_cmd_lin: float = 0.10
    stuck_odom_lin: float = 0.02
    stuck_cmd_ang: float = 0.30
    stuck_odom_ang: float = 0.05
    stuck_time_s: float = 3.0
    # HOLD
    hold_recover_s: float = 1.0
    hold_trip_s: float = 10.0
    # ARM harus punya detak jantung sesegar ini
    arm_heartbeat_max_age_s: float = 2.0
    required_cmd_vel_publishers: int = 1


@dataclass
class GuardOutput:
    state: str
    linear: float
    angular: float
    reason: str = ''
    speed_scale: float = 1.0
    cancel_goal: bool = False     # sekali: supervisor Nav2 harus membatalkan goal
    limited: bool = False         # perintah dipotong oleh batas kecepatan, skala, atau percepatan


class NavGuardLogic:
    def __init__(self, config: Optional[GuardConfig] = None, clock: Callable[[], float] = time.monotonic):
        self.cfg = config or GuardConfig()
        self.clock = clock
        self.state = DISARMED
        self.reason = 'belum di-ARM'
        self.events: list[tuple[float, str, str]] = []
        # input terakhir (waktu dari clock)
        self._hb_session: Optional[str] = None
        self._hb_counter = -1
        self._hb_at: Optional[float] = None
        self._scan_at: Optional[float] = None
        self._scan = {'front': math.inf, 'rear': math.inf, 'left': math.inf, 'right': math.inf}
        self._odom_at: Optional[float] = None
        self._odom = (0.0, 0.0)
        self._cmd_at: Optional[float] = None
        self._cmd = (0.0, 0.0)
        self._amcl: Optional[tuple] = None          # (x, y, yaw_deg, sd_xy, sd_yaw_deg)
        self._amcl_jump = False
        self._publishers = 1
        self._manual = False
        # keadaan internal
        self._last_out = (0.0, 0.0)
        self._last_step: Optional[float] = None
        self._hold_since: Optional[float] = None
        self._ok_since: Optional[float] = None
        self._stuck_since: Optional[float] = None
        self._pending_cancel = False

    # ------------------------------------------------------------------ pencatatan
    def _log(self, kind: str, text: str) -> None:
        self.events.append((self.clock(), kind, text))
        if len(self.events) > 500:
            del self.events[:100]

    def _set_state(self, new: str, reason: str) -> None:
        if new != self.state or reason != self.reason:
            self._log(new, reason)
        if new in (TRIPPED, DISARMED) and self.state in (ACTIVE, HOLD, ARMED):
            self._pending_cancel = True
        self.state, self.reason = new, reason
        if new in (TRIPPED, DISARMED):
            self._last_out = (0.0, 0.0)

    # ------------------------------------------------------------------ masukan operator
    def heartbeat(self, session_id: str, counter: int) -> tuple[bool, str]:
        """Detak jantung dari UI.  Sesi baru dibentuk oleh detak pertama; selanjutnya sesi harus sama dan penghitung harus naik."""
        try:
            counter = int(counter)
        except (TypeError, ValueError):
            return False, 'penghitung detak tidak valid'
        if not session_id:
            return False, 'session_id kosong'
        now = self.clock()
        if self._hb_session is None or (self.state in (DISARMED, TRIPPED) and session_id != self._hb_session):
            # sesi baru hanya boleh dimulai saat tidak ada gerak otomatis
            self._hb_session, self._hb_counter = session_id, -1
        if session_id != self._hb_session:
            return False, 'sesi lain'
        if counter <= self._hb_counter:
            return False, 'detak lama atau ganda'
        self._hb_counter, self._hb_at = counter, now
        return True, 'ok'

    def arm(self) -> tuple[bool, str]:
        """ARM kanal Nav.  Hanya dari DISARMED, dan hanya bila semua syarat awal benar."""
        if self.state == TRIPPED:
            return False, 'TRIPPED: lakukan DISARM dulu, periksa penyebab (%s)' % self.reason
        if self.state != DISARMED:
            return False, 'sudah %s' % self.state
        now = self.clock()
        problems = self._precondition_problems(now)
        if problems:
            self._log('ARM_DITOLAK', '; '.join(problems))
            return False, 'ARM ditolak: ' + '; '.join(problems)
        self._last_out = (0.0, 0.0)
        self._last_step = None
        self._amcl_jump = False                       # penanda lompatan dari sesi lama tidak boleh terbawa
        self._stuck_since = self._hold_since = self._ok_since = None
        self._set_state(ARMED, 'di-ARM operator')
        return True, 'ARMED'

    def disarm(self, reason: str = 'operator') -> tuple[bool, str]:
        """DISARM selalu diterima dari keadaan apa pun."""
        self._set_state(DISARMED, 'DISARM: ' + reason)
        return True, 'DISARMED'

    def stop(self) -> GuardOutput:
        """Berhenti tanpa syarat (tombol stop).  Selalu diterima."""
        self._set_state(DISARMED, 'stop operator')
        return GuardOutput(DISARMED, 0.0, 0.0, self.reason, cancel_goal=self._take_cancel())

    # ------------------------------------------------------------------ masukan sensor dan Nav2
    def note_scan(self, front: float, rear: float, left: float, right: float) -> None:
        self._scan_at = self.clock()
        self._scan = {'front': front, 'rear': rear, 'left': left, 'right': right}

    def note_odom(self, linear: float, angular: float) -> None:
        self._odom_at = self.clock()
        self._odom = (linear, angular)

    def note_nav_cmd(self, linear: float, angular: float) -> None:
        self._cmd_at = self.clock()
        self._cmd = (linear, angular)

    def note_amcl(self, x: float, y: float, yaw_deg: float, sd_xy: float, sd_yaw_deg: float) -> None:
        # lompatan hanya berarti saat penjaga bertugas; saat DISARMED operator boleh mengatur ulang pose awal (initialpose) dengan bebas
        if (self.state in (ARMED, ACTIVE, HOLD) and self._amcl is not None
                and math.hypot(x - self._amcl[0], y - self._amcl[1]) > self.cfg.amcl_max_jump_m):
            self._amcl_jump = True
        self._amcl = (x, y, yaw_deg, sd_xy, sd_yaw_deg)

    def note_cmd_vel_publishers(self, count: int) -> None:
        self._publishers = int(count)

    def note_manual_control(self, active: bool) -> None:
        self._manual = bool(active)

    def note_goal_done(self) -> None:
        """Nav2 menyelesaikan goal: kembali ke ARMED (tetap ARM, menunggu goal berikut)."""
        if self.state in (ACTIVE, HOLD):
            self._last_out = (0.0, 0.0)
            self._set_state(ARMED, 'goal selesai')

    # ------------------------------------------------------------------ pemeriksaan
    def _age(self, stamp: Optional[float], now: float) -> float:
        return math.inf if stamp is None else now - stamp

    def _precondition_problems(self, now: float) -> list[str]:
        c, problems = self.cfg, []
        if self._age(self._hb_at, now) > c.arm_heartbeat_max_age_s:
            problems.append('tidak ada detak jantung operator yang segar')
        if self._age(self._scan_at, now) > c.scan_max_age_s:
            problems.append('/scan tidak segar')
        if self._age(self._odom_at, now) > c.odom_max_age_s:
            problems.append('/odom tidak segar')
        if not c.require_amcl:
            pass
        elif self._amcl is None:
            problems.append('belum ada pose AMCL')
        elif self._amcl[3] > c.amcl_max_sd_xy_m or self._amcl[4] > c.amcl_max_sd_yaw_deg:
            problems.append('lokalisasi AMCL belum cukup baik (sd %.2f m, %.0f derajat)' % (self._amcl[3], self._amcl[4]))
        if self._publishers != c.required_cmd_vel_publishers:
            problems.append('penerbit /cmd_vel = %d (harus %d)' % (self._publishers, c.required_cmd_vel_publishers))
        if self._manual:
            problems.append('kendali manual sedang aktif')
        return problems

    def _trip_reason(self, now: float) -> Optional[str]:
        """Pelatuk BERAT: alasan bila ada, kalau tidak None."""
        c = self.cfg
        if self._age(self._hb_at, now) > c.heartbeat_trip_s:
            return 'detak jantung operator hilang > %.0f s' % c.heartbeat_trip_s
        if self._age(self._scan_at, now) > c.scan_max_age_s:
            return '/scan basi'
        if self._age(self._odom_at, now) > c.odom_max_age_s:
            return '/odom basi'
        if c.require_amcl:
            if self._amcl is None:
                return 'pose AMCL hilang'
            if self._amcl[3] > c.amcl_max_sd_xy_m or self._amcl[4] > c.amcl_max_sd_yaw_deg:
                return 'lokalisasi AMCL memburuk (sd %.2f m, %.0f derajat)' % (self._amcl[3], self._amcl[4])
            if self._amcl_jump:
                return 'pose AMCL melompat > %.1f m' % c.amcl_max_jump_m
        if self._publishers != c.required_cmd_vel_publishers:
            return 'penerbit /cmd_vel = %d (harus %d)' % (self._publishers, c.required_cmd_vel_publishers)
        return None

    def _hold_reason(self, now: float, lin: float, ang: float) -> Optional[str]:
        """Pelatuk RINGAN: alasan bila ada, kalau tidak None."""
        c = self.cfg
        if self._age(self._cmd_at, now) > c.nav_cmd_max_age_s:
            return 'perintah Nav2 basi'
        if not (math.isfinite(lin) and math.isfinite(ang)):
            return 'perintah Nav2 tidak valid'
        s = self._scan
        if lin > 1e-3 and s['front'] < c.front_stop_m:
            return 'halangan di depan %.2f m' % s['front']
        if lin < -1e-3 and s['rear'] < c.rear_stop_m:
            return 'halangan di belakang %.2f m' % s['rear']
        if abs(ang) > 1e-3 and min(s['left'], s['right']) < c.side_stop_m:
            return 'halangan di sisi %.2f m' % min(s['left'], s['right'])
        return None

    def _stuck(self, now: float, lin: float, ang: float) -> bool:
        c = self.cfg
        cmd_moves = abs(lin) > c.stuck_cmd_lin or abs(ang) > c.stuck_cmd_ang
        odom_still = abs(self._odom[0]) < c.stuck_odom_lin and abs(self._odom[1]) < c.stuck_odom_ang
        if cmd_moves and odom_still:
            self._stuck_since = self._stuck_since if self._stuck_since is not None else now
            return now - self._stuck_since > c.stuck_time_s
        self._stuck_since = None
        return False

    def snapshot(self) -> dict:
        """Ringkasan diagnostik untuk UI dan log (usia dalam detik, None bila belum pernah ada)."""
        now = self.clock()

        def age(stamp):
            a = self._age(stamp, now)
            return None if a == math.inf else round(a, 2)
        return {'state': self.state, 'reason': self.reason, 'heartbeat_age_s': age(self._hb_at), 'scan_age_s': age(self._scan_at),
                'odom_age_s': age(self._odom_at), 'nav_cmd_age_s': age(self._cmd_at),
                'scan_min_m': {k: (None if v == math.inf else round(v, 2)) for k, v in self._scan.items()},
                'amcl': None if self._amcl is None else {'x': round(self._amcl[0], 3), 'y': round(self._amcl[1], 3), 'yaw_deg': round(self._amcl[2], 1),
                                                         'sd_xy_m': round(self._amcl[3], 2), 'sd_yaw_deg': round(self._amcl[4], 1)},
                'cmd_vel_publishers': self._publishers, 'manual': self._manual}

    # ------------------------------------------------------------------ langkah utama
    def _take_cancel(self) -> bool:
        flag, self._pending_cancel = self._pending_cancel, False
        return flag

    def step(self) -> GuardOutput:
        now = self.clock()
        c = self.cfg
        dt = 0.0 if self._last_step is None else max(0.0, now - self._last_step)
        self._last_step = now

        if self.state in (DISARMED, TRIPPED):
            return GuardOutput(self.state, 0.0, 0.0, self.reason, cancel_goal=self._take_cancel())

        if self._manual:
            self._set_state(DISARMED, 'kendali manual mengambil alih')
            return GuardOutput(DISARMED, 0.0, 0.0, self.reason, cancel_goal=self._take_cancel())

        trip = self._trip_reason(now)
        if trip:
            self._set_state(TRIPPED, trip)
            return GuardOutput(TRIPPED, 0.0, 0.0, trip, cancel_goal=self._take_cancel())

        lin, ang = self._cmd
        if self.state == ARMED:
            # menunggu perintah segar dari Nav2
            if self._age(self._cmd_at, now) <= c.nav_cmd_max_age_s and (abs(lin) > 1e-6 or abs(ang) > 1e-6):
                self._set_state(ACTIVE, 'meneruskan perintah Nav2')
            else:
                return GuardOutput(ARMED, 0.0, 0.0, self.reason, cancel_goal=self._take_cancel())

        hold = self._hold_reason(now, lin, ang)
        if hold:
            if self.state != HOLD:
                self._hold_since, self._ok_since = now, None
                self._set_state(HOLD, hold)
            elif hold != self.reason:
                self._set_state(HOLD, hold)
            if self._hold_since is not None and now - self._hold_since > c.hold_trip_s:
                self._set_state(TRIPPED, 'HOLD bertahan > %.0f s (%s)' % (c.hold_trip_s, hold))
                return GuardOutput(TRIPPED, 0.0, 0.0, self.reason, cancel_goal=self._take_cancel())
            self._last_out = (0.0, 0.0)
            return GuardOutput(HOLD, 0.0, 0.0, hold, cancel_goal=self._take_cancel())
        if self.state == HOLD:
            self._ok_since = self._ok_since if self._ok_since is not None else now
            if now - self._ok_since < c.hold_recover_s:
                self._last_out = (0.0, 0.0)
                return GuardOutput(HOLD, 0.0, 0.0, self.reason)
            self._hold_since = self._ok_since = None
            self._set_state(ACTIVE, 'pulih dari HOLD')

        if self._stuck(now, lin, ang):
            self._set_state(TRIPPED, 'macet: perintah ada tetapi odometri diam > %.0f s' % c.stuck_time_s)
            return GuardOutput(TRIPPED, 0.0, 0.0, self.reason, cancel_goal=self._take_cancel())

        # skala detak jantung bertahap
        scale, limited = 1.0, False
        if self._age(self._hb_at, now) > c.heartbeat_slow_s:
            scale, limited = c.slow_scale, True
        out_lin = max(-c.max_reverse, min(c.max_forward, lin)) * scale
        out_ang = max(-c.max_angular, min(c.max_angular, ang)) * scale
        if (out_lin, out_ang) != (lin * scale, ang * scale):
            limited = True
        # percepatan dibatasi, pengereman langsung
        out_lin, lim1 = self._slew(out_lin, self._last_out[0], c.max_accel * dt)
        out_ang, lim2 = self._slew(out_ang, self._last_out[1], c.max_ang_accel * dt)
        self._last_out = (out_lin, out_ang)
        return GuardOutput(ACTIVE, out_lin, out_ang, self.reason, speed_scale=scale, limited=limited or lim1 or lim2,
                           cancel_goal=self._take_cancel())

    @staticmethod
    def _slew(target: float, previous: float, max_step: float) -> tuple[float, bool]:
        """Naikkan besar kecepatan paling banyak `max_step` per langkah; turunkan langsung."""
        if abs(target) <= abs(previous) or (target * previous < 0):
            if target * previous < 0 and abs(previous) > 1e-9:
                return 0.0, True          # balik arah: berhenti dulu
            return target, False
        step = max(max_step, 1e-9)
        if abs(target - previous) <= step:
            return target, False
        return previous + math.copysign(step, target - previous), True


# ---------------------------------------------------------------------- geofence goal
class Geofence:
    """Goal hanya boleh di dalam poligon greenhouse dan cukup jauh dari dinding."""

    def __init__(self, polygon: list[tuple[float, float]], min_wall_m: float = 0.4, max_goal_m: float = 6.0):
        if len(polygon) < 3:
            raise ValueError('poligon butuh minimal 3 titik')
        self.polygon, self.min_wall_m, self.max_goal_m = list(polygon), float(min_wall_m), float(max_goal_m)

    def _inside(self, x: float, y: float) -> bool:
        inside, n = False, len(self.polygon)
        for i in range(n):
            (x1, y1), (x2, y2) = self.polygon[i], self.polygon[(i + 1) % n]
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                inside = not inside
        return inside

    def _wall_distance(self, x: float, y: float) -> float:
        best, n = math.inf, len(self.polygon)
        for i in range(n):
            (x1, y1), (x2, y2) = self.polygon[i], self.polygon[(i + 1) % n]
            dx, dy = x2 - x1, y2 - y1
            length2 = dx * dx + dy * dy
            t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / length2))
            best = min(best, math.hypot(x - (x1 + t * dx), y - (y1 + t * dy)))
        return best

    def validate_goal(self, goal: tuple[float, float], robot: tuple[float, float]) -> tuple[bool, str]:
        gx, gy = goal
        if not (math.isfinite(gx) and math.isfinite(gy)):
            return False, 'koordinat goal tidak valid'
        if not self._inside(gx, gy):
            return False, 'goal di luar greenhouse'
        wall = self._wall_distance(gx, gy)
        if wall < self.min_wall_m:
            return False, 'goal terlalu dekat dinding (%.2f m < %.2f m)' % (wall, self.min_wall_m)
        distance = math.hypot(gx - robot[0], gy - robot[1])
        if distance > self.max_goal_m:
            return False, 'goal terlalu jauh (%.1f m > %.1f m)' % (distance, self.max_goal_m)
        return True, 'ok'
