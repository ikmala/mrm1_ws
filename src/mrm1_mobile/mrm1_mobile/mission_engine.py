"""Mesin misi stasiun (Jetson).  Modul MURNI: semua I/O lewat antarmuka yang disuntikkan (nav, capture, tilt, clock/sleep), sehingga diuji tanpa robot.

Prinsip keselamatan (tidak boleh dilonggarkan):
  * Engine TIDAK pernah menerbitkan perintah gerak.  Gerak hanya lewat `nav.send_goal` (= endpoint goal terjaga: geofence, ARMED/ACTIVE, batas 6 m).
  * Setiap siklus engine memeriksa keadaan penjaga; selain ARMED/ACTIVE -> goal dibatalkan, misi `paused` (alasan dicatat).  Engine tidak ARM sendiri.
  * Status misi PERSISTEN (log peristiwa JSONL + snapshot atomik).  Setelah proses/reboot, misi yang sedang berjalan dimuat sebagai `interrupted` dan
    TIDAK PERNAH bergerak sendiri: operator harus memverifikasi pose, ARM, lalu `resume(confirmed=True)`.
  * Stasiun tidak tercapai/ditolak = `skipped` dengan alasan; misi lanjut.  Frame yang sudah tersimpan tidak diulang saat resume (views_done).
"""
from __future__ import annotations

import json
import math
import os
import time

from . import mission_plan as plan_mod

PLANNED, RUNNING, PAUSED, INTERRUPTED, COMPLETED, ABORTED = 'planned', 'running', 'paused', 'interrupted', 'completed', 'aborted'
PENDING, NAVIGATING, CAPTURING, DONE, SKIPPED = 'pending', 'navigating', 'capturing', 'done', 'skipped'
GUARD_OK = ('ARMED', 'ACTIVE')

DEFAULTS = dict(tol_m=0.25, tol_rad=0.6, leg_tol_m=0.4, attempts=3, leg_timeout_s=180.0, stall_m=0.10, stall_s=25.0, poll_s=0.5,
                accept_grace_s=3.0, settle_s=1.0, tilt_settle_s=1.0, capture_retries=2, max_leg_m=plan_mod.MAX_LEG_M, count=1, interval_s=0.5)


class MissionStore:
    """<root>/<id>/mission.json (snapshot atomik) dan events.jsonl (hanya ditambah)."""

    def __init__(self, root, mission_id, wall=time.time):
        if not mission_id or any(c in mission_id for c in '/\\') or mission_id.startswith('.'):
            raise ValueError('id misi tidak valid: %r' % (mission_id,))
        self.dir = os.path.join(root, mission_id)
        self.wall = wall
        os.makedirs(self.dir, exist_ok=True)

    @property
    def snapshot_path(self):
        return os.path.join(self.dir, 'mission.json')

    def save(self, mission):
        tmp = self.snapshot_path + '.tmp'
        with open(tmp, 'w') as handle:
            json.dump(mission, handle, indent=1)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, self.snapshot_path)

    def event(self, kind, **fields):
        with open(os.path.join(self.dir, 'events.jsonl'), 'a') as handle:
            handle.write(json.dumps(dict(t=round(self.wall(), 3), type=kind, **fields)) + '\n')
            handle.flush()
            os.fsync(handle.fileno())

    def load(self):
        with open(self.snapshot_path) as handle:
            return json.load(handle)

    def events(self):
        path = os.path.join(self.dir, 'events.jsonl')
        if not os.path.isfile(path):
            return []
        out = []
        for line in open(path):
            try:
                out.append(json.loads(line))
            except ValueError:
                pass                                            # baris terpotong saat daya putus: abaikan
        return out


def new_mission(mission_id, stops, home=None, settings=None, now=None):
    cfg = dict(DEFAULTS, **(settings or {}))
    return dict(id=mission_id, state=PLANNED, created=now if now is not None else time.time(), settings=cfg, home=list(home) if home else None,
                reason='', stops=[dict(s, status=PENDING, views_done=[], attempts=0, note='') for s in stops], current=None, frames=0, home_done=False)


class MissionEngine:
    def __init__(self, store, mission, nav, capture, tilt, sleep=time.sleep, clock=time.monotonic):
        self.store, self.m, self.nav, self.capture, self.tilt = store, mission, nav, capture, tilt
        self.sleep, self.clock = sleep, clock
        self.cfg = mission['settings']
        self._stop = None                                        # 'pause' | 'abort' diminta dari luar

    # ------------------------------------------------------------------ pemuatan dan kendali
    @classmethod
    def load(cls, store, nav, capture, tilt, **kw):
        """Muat misi dari disk.  Yang sedang running/paused dianggap TERPUTUS (interrupted): tidak pernah lanjut gerak sendiri."""
        mission = store.load()
        engine = cls(store, mission, nav, capture, tilt, **kw)
        if mission['state'] == RUNNING:
            engine._set_state(INTERRUPTED, 'proses berhenti saat misi berjalan; butuh verifikasi pose, ARM, dan konfirmasi operator')
            store.event('interrupted_on_load')
        return engine

    def request(self, what):
        if what not in ('pause', 'abort'):
            raise ValueError(what)
        self._stop = what

    def _set_state(self, state, reason=''):
        self.m['state'], self.m['reason'] = state, reason
        self.store.save(self.m)
        self.store.event('state', state=state, reason=reason)

    def progress(self):
        stops = self.m['stops']
        return dict(state=self.m['state'], reason=self.m['reason'], total=len(stops), done=sum(s['status'] == DONE for s in stops),
                    skipped=sum(s['status'] == SKIPPED for s in stops), current=self.m['current'], frames=self.m['frames'])

    def start(self):
        if self.m['state'] != PLANNED:
            return False, 'misi sudah dimulai (%s); gunakan resume' % self.m['state']
        return self._run()

    def resume(self, confirmed):
        if self.m['state'] not in (INTERRUPTED, PAUSED):
            return False, 'misi tidak bisa dilanjutkan dari status %s' % self.m['state']
        if not confirmed:
            return False, 'operator belum mengonfirmasi (pose terverifikasi dan area aman)'
        self.store.event('resume_confirmed')
        return self._run()

    def abort(self):
        self.nav.cancel()
        self._set_state(ABORTED, 'dibatalkan operator')

    # ------------------------------------------------------------------ jalankan
    def _guard_ok(self):
        state = self.nav.guard_state()
        return state in GUARD_OK, state

    def _run(self):
        ok, state = self._guard_ok()
        if not ok:
            return False, 'penjaga %s: operator harus ARM dulu' % state            # tidak mengubah status misi
        self._stop = None
        self._set_state(RUNNING, '')
        for index, stop in enumerate(self.m['stops']):
            if stop['status'] in (DONE, SKIPPED):
                continue
            self.m['current'] = index
            outcome = self._do_stop(stop)
            self.store.save(self.m)
            if outcome in ('paused', 'aborted'):
                return False, self.m['reason']
        self.m['current'] = None
        if self.m['home'] and not self.m['home_done']:
            outcome = self._go_home()
            if outcome in ('paused', 'aborted'):
                return False, self.m['reason']                          # status sudah diset oleh _halt; jangan ditimpa COMPLETED
        self._set_state(COMPLETED, '')
        return True, 'selesai'

    def _halt(self, state, reason):
        self.nav.cancel()
        self.store.event('halt', why=reason)
        self._set_state(state, reason)
        return 'paused' if state == PAUSED else 'aborted'

    def _check_interrupt(self):
        """Kembalikan 'paused'/'aborted' bila harus berhenti, selain itu None."""
        if self._stop == 'abort':
            return self._halt(ABORTED, 'dibatalkan operator')
        if self._stop == 'pause':
            return self._halt(PAUSED, 'dijeda operator')
        ok, state = self._guard_ok()
        if not ok:
            return self._halt(PAUSED, 'penjaga %s (bukan ARMED/ACTIVE); ARM ulang lalu lanjutkan' % state)
        return None

    def _do_stop(self, stop):
        label = '%s/%s' % (stop['plant'], stop['station'])
        if not all(isinstance(stop.get(k), (int, float)) for k in ('x', 'y', 'yaw')):
            stop.update(status=SKIPPED, note='koordinat stasiun tidak lengkap')
            return 'skipped'
        stop['status'] = NAVIGATING
        self.store.save(self.m)
        self.store.event('stop_begin', stop=label)
        reached, why = self._navigate(stop)
        if why in ('paused', 'aborted'):
            return why
        if not reached:
            stop.update(status=SKIPPED, note=why)
            self.store.event('stop_skipped', stop=label, why=why)
            return 'skipped'
        stop['status'] = CAPTURING
        self.store.save(self.m)
        interrupted = self._capture_views(stop)
        if interrupted:
            return interrupted
        if stop['status'] == SKIPPED:                                                 # servo gagal / tidak ada frame: jangan ditimpa DONE
            return 'skipped'
        stop['status'] = DONE
        self.store.event('stop_done', stop=label, frames=len(stop['views_done']))
        return 'done'

    # ------------------------------------------------------------------ navigasi
    def _navigate(self, stop):
        goal = (stop['x'], stop['y'], stop['yaw'])
        why = 'tidak diketahui'
        for attempt in range(self.cfg['attempts']):
            stop['attempts'] = attempt + 1
            pose = self.nav.pose()
            if pose is None:
                interrupted = self._wait_or_interrupt(2.0)
                if interrupted:
                    return False, interrupted
                why = 'pose robot tidak diketahui'
                continue
            legs = plan_mod.split_goal(pose, goal, self.cfg['max_leg_m'])
            for number, leg in enumerate(legs):
                last = number == len(legs) - 1
                result, detail = self._drive(leg, self.cfg['tol_m'] if last else self.cfg['leg_tol_m'], self.cfg['tol_rad'] if last else math.pi)
                if result in ('paused', 'aborted'):
                    return False, result
                if result == 'rejected':
                    return False, 'goal ditolak penjaga: %s' % detail                # deterministik: jangan diulang
                if result != 'arrived':
                    why = '%s (percobaan %d)' % (result, attempt + 1)
                    break
            else:
                return True, 'tiba'
        return False, 'tidak tercapai: ' + why

    def _wait_or_interrupt(self, seconds):
        end = self.clock() + seconds
        while self.clock() < end:
            self.sleep(self.cfg['poll_s'])
            interrupted = self._check_interrupt()
            if interrupted:
                return interrupted
        return None

    def _drive(self, goal, tol_m, tol_rad):
        ok, detail = self.nav.send_goal(*goal)
        if not ok:
            interrupted = self._check_interrupt()                                    # penjaga baru saja lepas ARM? jeda, bukan lewati stasiun
            if interrupted:
                return interrupted, ''
            return 'rejected', detail
        t0 = self.clock()
        ref_pose, ref_t = self.nav.pose(), t0
        while True:
            self.sleep(self.cfg['poll_s'])
            interrupted = self._check_interrupt()
            if interrupted:
                return interrupted, ''
            now = self.clock()
            pose = self.nav.pose()
            if pose is not None:
                dist = math.hypot(pose[0] - goal[0], pose[1] - goal[1])
                if dist <= tol_m and abs(plan_mod.wrap(pose[2] - goal[2])) <= tol_rad:
                    self.nav.cancel()                                                # berhenti di sini; jangan biarkan goal sisa menggeser robot
                    return 'arrived', ''
                if ref_pose is None or math.hypot(pose[0] - ref_pose[0], pose[1] - ref_pose[1]) > self.cfg['stall_m']:
                    ref_pose, ref_t = pose, now
                elif now - ref_t > self.cfg['stall_s']:
                    self.nav.cancel()
                    return 'macet', ''
            if now - t0 > self.cfg['accept_grace_s'] and self.nav.goal_active() is False:
                self.nav.cancel()
                return 'goal selesai tetapi belum di stasiun', ''
            if now - t0 > self.cfg['leg_timeout_s']:
                self.nav.cancel()
                return 'waktu habis', ''

    # ------------------------------------------------------------------ capture
    def _capture_views(self, stop):
        interrupted = self._wait_or_interrupt(self.cfg['settle_s'])
        if interrupted:
            return interrupted
        sweep_id = '%s_%s_%s' % (self.m['id'], stop['plant'], stop['station'])
        for number, (view, servo) in enumerate(plan_mod.VIEWS):
            if view in stop['views_done']:
                continue                                                              # sudah tersimpan sebelum jeda/reboot
            interrupted = self._check_interrupt()
            if interrupted:
                return interrupted
            if not self.tilt.set_tilt(servo):
                stop.update(status=SKIPPED, note='servo tilt tidak merespons di %d' % servo)
                self.store.event('tilt_failed', stop=stop['plant'], servo=servo)
                return None
            interrupted = self._wait_or_interrupt(self.cfg['tilt_settle_s'])
            if interrupted:
                return interrupted
            ack = None
            for _ in range(self.cfg['capture_retries'] + 1):
                ack = self.capture.capture(dict(cmd='capture', mission=self.m['id'], plant_id=stop['plant'] + ('__seberang' if stop['station'] == 'seberang' else ''),
                                                count=self.cfg['count'], interval_s=self.cfg['interval_s'], station=stop['station'], tilt_deg=servo,
                                                sweep_id=sweep_id, view=view, reference=number == 0))
                if ack and ack.get('ok'):
                    break
            if not (ack and ack.get('ok')):
                self.store.event('capture_failed', stop=stop['plant'], view=view, error=(ack or {}).get('error'))
                stop['note'] = 'capture %s gagal: %s' % (view, (ack or {}).get('error'))
                continue
            stop['views_done'].append(view)
            self.m['frames'] += int(ack.get('frames', 0) or 0)
            self.store.save(self.m)
        self.tilt.set_tilt(plan_mod.AIM_TILT)
        if not stop['views_done']:
            stop.update(status=SKIPPED, note=stop['note'] or 'tidak ada frame tersimpan')
        return None

    def _go_home(self):
        self.store.event('home_begin')
        result, detail = self._drive(tuple(self.m['home']), 0.35, 0.8)
        self.m['home_done'] = result == 'arrived'
        self.store.event('home_end', result=result)
        return result if result in ('paused', 'aborted') else None
