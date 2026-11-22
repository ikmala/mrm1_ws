"""Sesi Nav2 di Jetson: pose awal -> mulai ulang Nav2/AMCL -> verifikasi (docs/saluran_perintah_terjaga.md, bagian pose awal).

Menjalankan HANYA sandbox Nav2 di domain 2 (jetson_nav2.launch.py).  TIDAK menyalakan cmd_relay (jalur perintah ke robot), jadi tidak ada yang bergerak.
Batasan dari kode yang ada: jangan menerbitkan /initialpose ke AMCL yang sudah aktif (filter partikel bisa macet permanen); pose diberikan dengan MEMULAI ULANG
Nav2/AMCL dari awal dengan initial_x/y/yaw baru.  Dijalankan di Jetson (domain 0 untuk /scan dan /amcl_pose lewat state_relay):

    python3 -m mrm1_mobile.nav_session refine --x 1.0 --y -2.0 --yaw 0.5      # usulan pose dari lidar (tidak mengubah apa pun)
    python3 -m mrm1_mobile.nav_session start  --x 1.0 --y -2.0 --yaw 0.5      # mulai ulang Nav2 dengan pose, lalu verifikasi
    python3 -m mrm1_mobile.nav_session verify | status | stop
Keluaran selalu satu objek JSON di baris terakhir.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

RUN_DIR = os.path.expanduser('~/mrm1_ws_auto/run')
LOG_DIR = os.path.expanduser('~/mrm1_ws_auto/logs')
STATE_FILE = os.path.join(RUN_DIR, 'nav_session.json')
DEFAULT_MAP = os.path.expanduser('~/mrm1_ws/maps/peta_Greenhouse.yaml')
GOAL_MIN_CLEARANCE_M = 0.30         # jarak dinding minimum di titik tujuan (robot_radius Nav2 0,25 m + margin)
REACH_CLEARANCE_M = 0.25            # lebar minimum yang dihitung 'bisa dilewati' untuk uji keterhubungan
LASER_OFFSET = (0.11, 0.0)

# syarat siap
MAX_SD_XY_M = 0.30
MAX_SD_YAW_DEG = 15.0
MAX_POSE_DIFF_M = 0.30
MAX_POSE_DIFF_DEG = 10.0


def _wrap_deg(rad):
    return math.degrees(math.remainder(rad, 2 * math.pi))


def build_launch_command(map_yaml, pose, robot_domain=0, cmd_relay=False):
    """Perintah shell peluncuran sandbox Nav2.  cmd_relay (jalur perintah Nav2 ke penjaga) BAWAAN MATI; hanya menyala bila operator memintanya
    secara eksplisit (`motion`).  Walau menyala, robot hanya bergerak bila penjaga di-ARM (syarat ARM: verifikasi lidar-peta siap)."""
    x, y, yaw = pose
    return ['bash', '-lc',
            'export MRM1_ROS_DOMAIN_ID=2; source ~/mrm1_ws_auto/ros_auto.sh >/dev/null 2>&1; '
            f'exec ros2 launch mrm1_mobile jetson_nav2.launch.py map:={map_yaml} initial_x:={x:.4f} initial_y:={y:.4f} initial_yaw:={yaw:.5f} '
            f'src_domain:={robot_domain} cmd_relay:={"true" if cmd_relay else "false"}']


def pose_error(grid, pose, min_clearance=0.15):
    """Alasan pose TIDAK boleh dipakai (di luar peta atau menempel dinding), atau None.  Cegah klik operator yang jelas salah sebelum Nav2 dimulai ulang."""
    x, y, yaw = pose
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return 'pose tidak berhingga'
    height, width = grid.occupied.shape
    col = (x - grid.origin[0]) / grid.resolution
    row = (height - 1) - (y - grid.origin[1]) / grid.resolution
    if not (0 <= col < width and 0 <= row < height):
        return 'pose di luar peta'
    if grid.distance_at(x, y) < min_clearance:
        return 'pose menempel atau di dalam dinding peta (jarak %.2f m < %.2f m)' % (grid.distance_at(x, y), min_clearance)
    if not grid.is_known_free(x, y):
        return 'pose berada di area yang tidak dikenal pada peta (belum pernah dipindai)'
    return None


def default_geofence_path(map_yaml):
    return map_yaml.replace('.yaml', '_geofence.json')


def load_geofence(path, map_yaml):
    """Muat geofence.  GAGAL-TERTUTUP: berkas hilang, belum disetujui operator (`reviewed`), atau dibuat dari peta yang berbeda (md5) = ditolak.
    Kembalikan (Geofence, None) atau (None, alasan)."""
    import hashlib
    from mrm1_mobile.nav_guard_logic import Geofence
    try:
        with open(path) as handle:
            data = json.load(handle)
        polygon = [(float(x), float(y)) for x, y in data['polygon']]
    except (OSError, ValueError, KeyError, TypeError):
        return None, 'geofence tidak ada atau rusak: %s' % path
    if data.get('reviewed') is not True:
        return None, 'geofence BELUM disetujui operator (reviewed=false); periksa pratinjau lalu setujui dengan tools/make_geofence.py --approve'
    try:
        with open(map_yaml.replace('.yaml', '.pgm'), 'rb') as handle:
            current = hashlib.md5(handle.read()).hexdigest()
    except OSError:
        return None, 'berkas peta tidak terbaca untuk memeriksa kecocokan geofence'
    if data.get('map_md5') != current:
        return None, 'geofence dibuat dari peta yang berbeda (md5 tidak cocok); buat dan setujui ulang'
    try:
        return Geofence(polygon, min_wall_m=0.4, max_goal_m=6.0), None
    except ValueError as exc:
        return None, str(exc)


def validate_goal(grid, geofence, goal, robot, active_goals=0, min_clearance=GOAL_MIN_CLEARANCE_M):
    """Validasi goal navigasi.  Fungsi murni.  Kembalikan (ok, daftar alasan); semua syarat yang gagal dicantumkan.

    goal = (x, y, yaw), robot = (x, y).  Syarat: geofence (di dalam poligon, jarak dinding poligon, jarak maksimum), sel tujuan DIKETAHUI bebas dengan jarak dinding cukup,
    tujuan TERHUBUNG dengan posisi robot lewat ruang bebas (bukan di balik dinding/tanaman), dan tidak ada goal aktif (None = status tidak terbaca -> ditolak).
    """
    reasons = []
    gx, gy, gyaw = goal
    if not all(math.isfinite(v) for v in (gx, gy, gyaw, robot[0], robot[1])):
        return False, ['goal atau posisi robot tidak berhingga']
    ok, message = geofence.validate_goal((gx, gy), robot)
    if not ok:
        reasons.append(message)
    if grid.distance_at(gx, gy) < min_clearance:
        reasons.append('tujuan terlalu dekat dinding/tanaman pada peta (%.2f m < %.2f m)' % (grid.distance_at(gx, gy), min_clearance))
    elif not grid.is_known_free(gx, gy):
        reasons.append('tujuan di area yang tidak dikenal pada peta')
    else:
        import numpy as np
        from scipy import ndimage
        known = grid.known_free if grid.known_free is not None else ~grid.occupied
        labels, _ = ndimage.label((grid.dist >= REACH_CLEARANCE_M) & known & ~grid.occupied)

        def cell(x, y):
            return (int(round((grid.occupied.shape[0] - 1) - (y - grid.origin[1]) / grid.resolution)), int(round((x - grid.origin[0]) / grid.resolution)))
        rr, rc = cell(*robot)
        gr, gc = cell(gx, gy)
        inside = lambda r, c: 0 <= r < labels.shape[0] and 0 <= c < labels.shape[1]            # noqa: E731
        robot_label = labels[rr, rc] if inside(rr, rc) else 0
        if robot_label == 0:
            reasons.append('posisi robot menurut AMCL tidak berada di ruang bebas peta; tidak bisa memastikan tujuan terjangkau')
        elif not inside(gr, gc) or labels[gr, gc] != robot_label:
            reasons.append('tujuan tidak terhubung dengan posisi robot lewat ruang bebas (terhalang dinding atau tanaman)')
    if active_goals is None:
        reasons.append('status goal Nav2 tidak bisa dibaca; goal baru ditolak')
    elif active_goals > 0:
        reasons.append('masih ada %d goal Nav2 aktif; batalkan dulu' % active_goals)
    return (not reasons), reasons


def decide_ready(requested, amcl, match, session_start, max_sd_xy=MAX_SD_XY_M, max_sd_yaw=MAX_SD_YAW_DEG, max_diff=MAX_POSE_DIFF_M,
                 max_diff_deg=MAX_POSE_DIFF_DEG, score_min=0.85, inlier_min=0.85, active_goals=0):
    """Putuskan apakah sesi siap.  Fungsi murni (mudah diuji).

    requested: (x, y, yaw) yang dikonfirmasi operator.  amcl: dict(x, y, yaw, sd_xy, sd_yaw_deg, stamp) atau None.
    match: dict(score, inlier) lidar-peta pada pose AMCL, atau None.  session_start: waktu (detik) sesi dimulai; pose AMCL harus lebih baru.
    Kembalikan (siap: bool, alasan: list[str]).  Tiap syarat yang gagal dicatat; siap hanya bila daftar alasan kosong.
    """
    reasons = []
    # goal Nav2 yang masih aktif akan bergerak begitu penjaga di-ARM; ARM hanya boleh tanpa goal aktif.  None = status tidak terbaca (gagal-tertutup).
    if active_goals is None:
        reasons.append('status goal Nav2 tidak bisa dibaca; ARM ditolak')
    elif active_goals > 0:
        reasons.append('masih ada %d goal Nav2 yang aktif; batalkan dulu sebelum ARM' % active_goals)
    if amcl is None:
        return False, ['belum ada pose AMCL dari sesi ini'] + reasons
    if amcl['stamp'] < session_start:
        reasons.append('pose AMCL lebih tua dari awal sesi (pose latched sesi lama, diabaikan)')
    if amcl['sd_xy'] > max_sd_xy or amcl['sd_yaw_deg'] > max_sd_yaw:
        reasons.append('AMCL belum konvergen (sd %.2f m, %.0f derajat; batas %.2f m, %.0f derajat)' % (amcl['sd_xy'], amcl['sd_yaw_deg'], max_sd_xy, max_sd_yaw))
    dist = math.hypot(amcl['x'] - requested[0], amcl['y'] - requested[1])
    dyaw = abs(_wrap_deg(amcl['yaw'] - requested[2]))
    if dist > max_diff or dyaw > max_diff_deg:
        reasons.append('pose AMCL menyimpang dari pose yang diminta (%.2f m, %.1f derajat; batas %.2f m, %.0f derajat)' % (dist, dyaw, max_diff, max_diff_deg))
    if match is None or not all(math.isfinite(match.get(k, math.nan)) for k in ('score', 'inlier')):
        reasons.append('kecocokan lidar-peta tidak bisa dihitung (pemindaian kurang)')
    elif match['score'] < score_min or match['inlier'] < inlier_min:
        reasons.append('lidar tidak cocok dengan peta pada pose ini (skor %.2f < %.2f atau inlier %.0f%% < %.0f%%)'
                       % (match['score'], score_min, 100 * match['inlier'], 100 * inlier_min))
    return (not reasons), reasons


# ----------------------------------------------------------------------------- proses sesi
def _load_state():
    try:
        with open(STATE_FILE) as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def _save_state(state):
    os.makedirs(RUN_DIR, exist_ok=True)
    with open(STATE_FILE, 'w') as handle:
        json.dump(state, handle, indent=1)


def _alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def stop_session(timeout=15.0):
    """Hentikan sesi Nav2 (seluruh grup proses): SIGINT dulu, SIGKILL bila perlu.  Kembalikan True bila ada yang dihentikan."""
    state = _load_state()
    if not state or not state.get('pid') or not _alive(state['pid']):
        if state:
            state['running'] = False
            _save_state(state)
        return False
    pgid = os.getpgid(state['pid'])
    os.killpg(pgid, signal.SIGINT)
    end = time.time() + timeout
    while time.time() < end and _alive(state['pid']):
        time.sleep(0.3)
    if _alive(state['pid']):
        os.killpg(pgid, signal.SIGKILL)
        time.sleep(0.5)
    state['running'] = False
    _save_state(state)
    return True


def start_session(map_yaml, pose, cmd_relay=False):
    stop_session()
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, 'nav_session_%s.log' % time.strftime('%Y%m%d_%H%M%S')), 'w')
    proc = subprocess.Popen(build_launch_command(map_yaml, pose, cmd_relay=cmd_relay), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    state = dict(running=True, pid=proc.pid, map=map_yaml, requested=list(pose), started=time.time(), log=log.name, motion=bool(cmd_relay))
    _save_state(state)
    return state


# ----------------------------------------------------------------------------- akuisisi data (rclpy, domain 0)
def _collect(seconds_scans=12.0, k=5, amcl_wait=0.0):
    """Ambil k pemindaian /scan dan (bila ada) pose AMCL terbaru dari domain 0."""
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan

    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from mrm1_mobile.pose_refine import Scan
    rclpy.init(domain_id=0)
    node = rclpy.create_node('nav_session_probe')
    scans, amcl = [], [None]
    node.create_subscription(LaserScan, '/scan', lambda m: scans.append(Scan(np.array(m.ranges, dtype=float), m.angle_min, m.angle_increment, m.range_min, m.range_max)),
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_amcl(m):
        c, p = m.pose.covariance, m.pose.pose
        q = p.orientation
        amcl[0] = dict(x=p.position.x, y=p.position.y, yaw=math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
                       sd_xy=math.sqrt(max(c[0], c[7], 0.0)), sd_yaw_deg=math.degrees(math.sqrt(max(c[35], 0.0))), stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.time() + max(seconds_scans, amcl_wait)
    while time.time() < end and (len(scans) < k or (amcl_wait and amcl[0] is None)):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    return scans[-k:], amcl[0]


GOALS_MAX_AGE_S = 3.0
GOALS_MIN_UPTIME_S = 8.0


def goals_from_message(message, now, max_age=GOALS_MAX_AGE_S, min_uptime=GOALS_MIN_UPTIME_S):
    """Jumlah goal Nav2 aktif dari pesan /auto/nav_goals milik cancel_relay, atau None bila TIDAK bisa dipercaya (gagal-tertutup).

    Tidak dipercaya bila: tidak ada pesan, pesan lebih tua dari max_age (relay mati/macet), relay baru menyala (langganan statusnya belum sempat terbentuk),
    atau tidak ada satu pun server aksi Nav2 yang siap (Nav2 belum naik: tidak bisa menyatakan tidak ada goal).
    """
    if not message or not isinstance(message, dict):
        return None
    try:
        age = now - float(message['t'])
        live, uptime = int(message['live']), float(message['uptime_s'])
        servers = message.get('servers') or {}
    except (KeyError, TypeError, ValueError):
        return None
    if age > max_age or age < -max_age or uptime < min_uptime or not any(servers.values()):
        return None
    return live


def active_goals(wait_s=4.0):
    """Jumlah goal Nav2 aktif menurut cancel_relay (domain 0); None bila tidak bisa dipercaya."""
    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        rclpy.init(domain_id=0)
        node = rclpy.create_node('nav_session_goals')
        latest = [None]
        node.create_subscription(String, '/auto/nav_goals', lambda m: latest.__setitem__(0, json.loads(m.data)), QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        end = time.time() + wait_s
        while time.time() < end and latest[0] is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        message = latest[0]
        node.destroy_node()
        rclpy.try_shutdown()
        return goals_from_message(message, time.time())
    except Exception:                                              # noqa: BLE001
        return None


def _grid(map_yaml):
    from mrm1_mobile.pose_refine import MapGrid
    return MapGrid.load(map_yaml)


def cmd_refine(args):
    from mrm1_mobile.pose_refine import median_scan, refine
    import numpy as np
    scans, _ = _collect()
    if len(scans) < 3:
        return dict(ok=False, error='pemindaian /scan tidak cukup (%d)' % len(scans))
    grid = _grid(args.map)
    problem = pose_error(grid, (args.x, args.y, args.yaw))
    if problem:
        return dict(ok=False, error=problem)
    result = refine(grid, median_scan(scans), (args.x, args.y, args.yaw), laser_offset=LASER_OFFSET)
    import math as m
    c, s = m.cos(result.yaw), m.sin(result.yaw)
    scan = median_scan(scans)
    ranges, angles = np.array(scan.ranges), scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
    keep = np.isfinite(ranges) & (ranges > 0.15) & (ranges < scan.range_max * 0.98)
    bx, by = ranges[keep] * np.cos(angles[keep]) + LASER_OFFSET[0], ranges[keep] * np.sin(angles[keep])
    stride = max(1, len(bx) // 300)                                  # overlay untuk UI: paling banyak sekitar 300 titik
    overlay = [[round(float(result.x + c * px - s * py), 3), round(float(result.y + s * px + c * py), 3)] for px, py in zip(bx[::stride], by[::stride])]
    return dict(ok=True, requested=[args.x, args.y, args.yaw], proposal=dict(x=result.x, y=result.y, yaw=result.yaw), score=result.score,
                inlier=result.inlier_fraction, ambiguity=result.ambiguity, verdict=result.verdict, reasons=result.reasons, overlay=overlay)


def _verify(state, wait_s):
    from mrm1_mobile.pose_capture import score_at
    from mrm1_mobile.pose_refine import median_scan
    # paksa satu pembaruan AMCL walau robot diam (layanan ada di sandbox domain 2)
    subprocess.run(['bash', '-lc', 'export MRM1_ROS_DOMAIN_ID=2; source ~/mrm1_ws_auto/ros_auto.sh >/dev/null 2>&1; '
                    'timeout 10 ros2 service call /request_nomotion_update std_srvs/srv/Empty >/dev/null 2>&1'], timeout=20)
    scans, amcl = _collect(seconds_scans=wait_s, k=5, amcl_wait=wait_s)
    match = None
    if amcl is not None and len(scans) >= 3:
        score, inlier, _ = score_at(_grid(state['map']), median_scan(scans), (amcl['x'], amcl['y'], amcl['yaw']), LASER_OFFSET)
        match = dict(score=score, inlier=inlier)
    goals = active_goals()
    ready, reasons = decide_ready(tuple(state['requested']), amcl, match, state['started'], active_goals=goals)
    return dict(ok=True, ready=ready, reasons=reasons, amcl=amcl, match=match, requested=state['requested'], active_goals=goals)


def _send_goal(x, y, yaw, timeout=8.0):
    """Kirim NavigateToPose ke sandbox Nav2 (domain 2) dan kembalikan SEGERA setelah diterima/ditolak (tidak menunggu hasil)."""
    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    rclpy.init(domain_id=2)
    node = rclpy.create_node('nav_session_goal')
    try:
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        if not client.wait_for_server(timeout_sec=timeout):
            return False, 'server navigate_to_pose di sandbox tidak siap'
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        handle = future.result()
        return bool(handle and handle.accepted), ('diterima' if handle and handle.accepted else 'ditolak oleh Nav2')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def cmd_goal(args):
    state = _load_state()
    if not state or not state.get('running') or not _alive(state['pid']):
        return dict(ok=False, error='tidak ada sesi Nav2 yang berjalan')
    geofence, problem = load_geofence(args.geofence or default_geofence_path(state['map']), state['map'])
    if geofence is None:
        return dict(ok=False, error=problem)
    goals = active_goals()
    valid, reasons = validate_goal(_grid(state['map']), geofence, (args.x, args.y, args.yaw), (args.robot_x, args.robot_y), active_goals=goals)
    if not valid:
        return dict(ok=False, error='goal ditolak', reasons=reasons)
    accepted, message = _send_goal(args.x, args.y, args.yaw)
    return dict(ok=accepted, accepted=accepted, message=message, goal=[args.x, args.y, args.yaw])


def cmd_start(args):
    problem = pose_error(_grid(args.map), (args.x, args.y, args.yaw))
    if problem:
        return dict(ok=False, error=problem)                        # tidak menyentuh sesi yang sedang berjalan
    state = start_session(args.map, (args.x, args.y, args.yaw), cmd_relay=args.cmd_relay)
    end = time.time() + args.timeout
    result = None
    while time.time() < end:
        time.sleep(5)
        if not _alive(state['pid']):
            return dict(ok=False, error='proses Nav2 berhenti sendiri; lihat log ' + state['log'])
        result = _verify(state, wait_s=6.0)
        if result['amcl'] is not None and result['amcl']['stamp'] >= state['started']:
            break
    result = result or dict(ok=False, error='tidak ada hasil verifikasi')
    result['log'] = state['log']
    result['elapsed_s'] = round(time.time() - state['started'], 1)
    return result


def cmd_verify(args):
    state = _load_state()
    if not state or not state.get('running') or not _alive(state['pid']):
        return dict(ok=False, error='tidak ada sesi Nav2 yang berjalan')
    return _verify(state, wait_s=8.0)


def cmd_stop(args):
    return dict(ok=True, stopped=stop_session())


def cmd_status(args):
    state = _load_state()
    running = bool(state and state.get('running') and _alive(state['pid']))
    return dict(ok=True, running=running, motion=bool(state.get('motion')) if state else False, requested=state.get('requested') if state else None, map=state.get('map') if state else None,
                uptime_s=round(time.time() - state['started'], 1) if running else None)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name, fn in (('refine', cmd_refine), ('start', cmd_start), ('verify', cmd_verify), ('stop', cmd_stop), ('status', cmd_status)):
        p = sub.add_parser(name)
        p.set_defaults(fn=fn)
        if name in ('refine', 'start'):
            p.add_argument('--x', type=float, required=True)
            p.add_argument('--y', type=float, required=True)
            p.add_argument('--yaw', type=float, required=True)
            p.add_argument('--map', default=DEFAULT_MAP)
        if name == 'start':
            p.add_argument('--timeout', type=float, default=120.0)
            p.add_argument('--cmd-relay', action='store_true', help='nyalakan relay perintah Nav2 ke penjaga (gerak otonom diizinkan; tetap butuh ARM)')
    pg = sub.add_parser('goal')
    pg.set_defaults(fn=cmd_goal)
    for a in ('x', 'y', 'yaw', 'robot-x', 'robot-y'):
        pg.add_argument('--' + a, type=float, required=True)
    pg.add_argument('--geofence', default='')
    args = ap.parse_args(argv)
    result = args.fn(args)
    print(json.dumps(result))
    return 0 if result.get('ok') else 1


if __name__ == '__main__':
    raise SystemExit(main())
