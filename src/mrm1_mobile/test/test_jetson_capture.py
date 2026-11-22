"""jetson_capture: parse_command (murni) dan uji integrasi dengan penerbit kamera PALSU di domain ROS terisolasi."""
import json
import os
import queue
import signal
import subprocess
import sys
import textwrap
import threading
import time

import cv2
import numpy as np
import pytest

from mrm1_mobile import capture_store as cs
from mrm1_mobile.jetson_capture import parse_command

# ----------------------------------------------------------------------------- parse_command
GOOD = dict(cmd='capture', id='a1', mission='M1', plant_id='GHB-R2-01', count=3, interval_s=1.0, station='depan', tilt_deg=55)


def test_parse_ok_and_defaults():
    cmd, err = parse_command(json.dumps(dict(cmd='capture', mission='M1', plant_id='P1')))
    assert err is None and cmd['count'] == 3 and cmd['interval_s'] == 1.0 and cmd['tilt_deg'] is None
    assert parse_command(json.dumps({'cmd': 'cancel'}))[0]['cmd'] == 'cancel'


@pytest.mark.parametrize('text', ['bukan json', '[1]', json.dumps({'cmd': 'hapus'}), json.dumps(dict(GOOD, mission='../x')), json.dumps(dict(GOOD, plant_id='a b')),
                                  json.dumps(dict(GOOD, count=0)), json.dumps(dict(GOOD, count=21)), json.dumps(dict(GOOD, count=True)), json.dumps(dict(GOOD, count='3')),
                                  json.dumps(dict(GOOD, interval_s=-1)), json.dumps(dict(GOOD, interval_s=99)), json.dumps(dict(GOOD, tilt_deg=200)), json.dumps(dict(GOOD, tilt_deg=True))])
def test_parse_rejects_invalid(text):
    cmd, err = parse_command(text)
    assert cmd is None and err


# ----------------------------------------------------------------------------- integrasi
ROBOT = 83
ENV = dict(os.environ, ROS_LOCALHOST_ONLY='1')

CAMERA = textwrap.dedent('''
    import sys, time, rclpy, numpy as np
    from sensor_msgs.msg import Image, CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    domain, fps, stop_after = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
    rclpy.init(domain_id=domain); n = rclpy.create_node('fake_zed')
    pr = n.create_publisher(Image, '/zed/zed_node/rgb/image_rect_color', qos_profile_sensor_data)
    pd = n.create_publisher(Image, '/zed/zed_node/depth/depth_registered', qos_profile_sensor_data)
    pi = n.create_publisher(CameraInfo, '/zed/zed_node/rgb/camera_info', qos_profile_sensor_data)
    H, W, counter, t0 = 48, 64, 0, time.time()
    while stop_after <= 0 or time.time() - t0 < stop_after:
        counter += 1
        stamp = n.get_clock().now().to_msg()
        rgb = Image(); rgb.header.stamp = stamp; rgb.header.frame_id = 'camera_color_optical_frame'; rgb.height, rgb.width, rgb.encoding, rgb.step = H, W, 'bgr8', W * 3
        rgb.data = np.full((H, W, 3), counter % 250, dtype=np.uint8).tobytes()
        dep = Image(); dep.header = rgb.header; dep.height, dep.width, dep.encoding, dep.step = H, W, '32FC1', W * 4
        dep.data = np.full((H, W), 1.5, dtype=np.float32).tobytes()
        info = CameraInfo(); info.header = rgb.header; info.height, info.width, info.k = H, W, [60.0, 0.0, 32.0, 0.0, 60.0, 24.0, 0.0, 0.0, 1.0]
        pr.publish(rgb); pd.publish(dep); pi.publish(info)
        print('FRAME', counter, flush=True)
        time.sleep(1.0 / fps)
''')

CLIENT = textwrap.dedent('''
    import sys, time, json, rclpy
    from std_msgs.msg import String
    domain, secs = int(sys.argv[1]), float(sys.argv[2])
    cmds = [json.loads(a) for a in sys.argv[3:]]
    rclpy.init(domain_id=domain); n = rclpy.create_node('client')
    pub = n.create_publisher(String, '/capture/command', 10); acks = []; states = []
    n.create_subscription(String, '/capture/ack', lambda m: acks.append(json.loads(m.data)), 10)
    n.create_subscription(String, '/capture/state', lambda m: states.append(json.loads(m.data)), 10)
    end = time.time() + secs; sent = False
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
        if not sent and time.time() > end - secs + 3.0:
            for c in cmds:
                pub.publish(String(data=json.dumps(c))); time.sleep(0.4)
            sent = True
    print(json.dumps(dict(acks=acks, states=states[-2:])))
''')


class Proc:
    def __init__(self, code, *args):
        self.p = subprocess.Popen([sys.executable, '-u', '-c', code, *map(str, args)], env=ENV, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.q = queue.Queue()
        threading.Thread(target=lambda: [self.q.put(line.strip()) for line in self.p.stdout], daemon=True).start()

    def wait_line(self, prefix, timeout):
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            if line.startswith(prefix):
                return line
        return None

    def stop(self):
        if self.p.poll() is None:
            self.p.kill()


ALL = []


@pytest.fixture(autouse=True)
def _cleanup():
    yield
    for proc in ALL:
        proc.stop()
    ALL.clear()


def spawn(code, *args):
    proc = Proc(code, *args)
    ALL.append(proc)
    return proc


def run_node(root, **params):
    args = [sys.executable, '-m', 'mrm1_mobile.jetson_capture', '--ros-args', '-p', f'root:={root}', '-p', f'preview_path:={root}/preview.jpg', '-p', 'preview_period_s:=1.0']
    for k, v in params.items():
        args += ['-p', f'{k}:={v}']
    proc = subprocess.Popen(args, env=dict(ENV, ROS_DOMAIN_ID=str(ROBOT)), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ALL.append(type('P', (), {'stop': lambda self, p=proc: p.kill()})())
    time.sleep(2.5)
    return proc


def client(secs, *cmds):
    proc = spawn(CLIENT, ROBOT, secs, *[json.dumps(c) for c in cmds])
    line = proc.wait_line('{', secs + 25)
    assert line, 'klien tidak menghasilkan keluaran'
    return json.loads(line)


def test_capture_saves_fresh_frames_in_plant_scan_format_with_manifest_and_preview(tmp_path):
    run_node(str(tmp_path / 'cap'))
    cam = spawn(CAMERA, ROBOT, 10, 0)
    assert cam.wait_line('FRAME', 20)
    out = client(16, dict(cmd='capture', id='r1', mission='M1', plant_id='GHB-R2-01', count=2, interval_s=0.5, station='depan', tilt_deg=55, sweep_id='sw1', view='tengah', reference=True))
    ack = [a for a in out['acks'] if a.get('id') == 'r1'][-1]
    assert ack['ok'] and ack['frames'] == 2 and ack['bytes'] > 0, ack
    for folder in ack['folders']:
        assert sorted(os.listdir(folder)) == ['MANIFEST.json', 'camera_info.json', 'depth_m.npy', 'depth_mm.png', 'rgb.png', 'rgb_full.png', 'scan.json']
        assert cs.verify_manifest(folder) == []
        scan = json.load(open(os.path.join(folder, 'scan.json')))
        assert scan['mission'] == 'M1' and scan['plant_id'] == 'GHB-R2-01' and scan['station'] == 'depan' and scan['tilt_deg'] == 55 and scan['robot_pose'] is None
        assert scan['sweep_id'] == 'sw1' and scan['view'] == 'tengah' and scan['reference'] is True
        assert cv2.imread(os.path.join(folder, 'depth_mm.png'), cv2.IMREAD_UNCHANGED).shape == (12, 16)                  # faktor bawaan 4 (sama dengan data nyata lama)
    counters = [int(cv2.imread(os.path.join(f, 'rgb_full.png'))[0, 0, 0]) for f in ack['folders']]
    assert counters[1] > counters[0]                                              # dua frame BERBEDA, bukan frame yang sama dua kali
    assert os.path.isfile(str(tmp_path / 'cap' / 'preview.jpg')) and cv2.imread(str(tmp_path / 'cap' / 'preview.jpg')).shape[1] == 320
    assert out['states'] and out['states'][-1]['camera_ok'] is True and out['states'][-1]['saved'] == 2


def test_no_camera_gives_an_error_not_a_stale_frame(tmp_path):
    run_node(str(tmp_path / 'cap'), frame_timeout_s=2.0)
    out = client(12, dict(cmd='capture', id='r2', mission='M1', plant_id='P1', count=1))
    ack = [a for a in out['acks'] if a.get('id') == 'r2'][-1]
    assert not ack['ok'] and 'kamera tidak mengirim frame' in ack['error'] and ack['frames'] == 0
    assert not os.path.isdir(str(tmp_path / 'cap' / 'M1' / 'P1')) or cs.list_frames(str(tmp_path / 'cap'), 'M1') == []


def test_camera_that_stops_mid_capture_leaves_only_complete_frames(tmp_path):
    run_node(str(tmp_path / 'cap'), frame_timeout_s=2.0)
    cam = spawn(CAMERA, ROBOT, 10, 7.0)                                            # kamera mati 7 s setelah mulai
    assert cam.wait_line('FRAME', 20)
    out = client(18, dict(cmd='capture', id='r3', mission='M1', plant_id='P1', count=6, interval_s=1.5))
    ack = [a for a in out['acks'] if a.get('id') == 'r3'][-1]
    assert not ack['ok'] and 0 < ack['frames'] < 6
    frames = cs.list_frames(str(tmp_path / 'cap'), 'M1')
    assert len(frames) == ack['frames'] and all(cs.verify_manifest(f) == [] for _, f in frames)
    assert not [e for _, _, fs in os.walk(tmp_path / 'cap') for e in fs if e.endswith('.tmp')]


def test_second_command_while_busy_is_rejected_and_invalid_command_explained(tmp_path):
    run_node(str(tmp_path / 'cap'))
    cam = spawn(CAMERA, ROBOT, 10, 0)
    assert cam.wait_line('FRAME', 20)
    out = client(16, dict(cmd='capture', id='a', mission='M1', plant_id='P1', count=3, interval_s=1.5), dict(cmd='capture', id='b', mission='M1', plant_id='P2', count=1),
                 dict(cmd='capture', id='c', mission='../etc', plant_id='P3'))
    by_id = {a.get('id'): a for a in out['acks'] if a.get('id')}
    assert by_id['a']['ok'] and by_id['a']['frames'] == 3
    assert not by_id['b']['ok'] and 'sedang berjalan' in by_id['b']['error']
    assert any(not a['ok'] and 'tidak valid' in (a.get('error') or '') for a in out['acks'] if not a.get('id'))
    assert cs.list_frames(str(tmp_path / 'cap'), 'M1') and all(p == 'P1' for p, _ in cs.list_frames(str(tmp_path / 'cap'), 'M1'))


def test_cancel_stops_after_the_current_frame(tmp_path):
    run_node(str(tmp_path / 'cap'))
    cam = spawn(CAMERA, ROBOT, 10, 0)
    assert cam.wait_line('FRAME', 20)
    out = client(16, dict(cmd='capture', id='x', mission='M1', plant_id='P1', count=10, interval_s=2.0), {'cmd': 'cancel', 'id': 'stop'})
    ack = [a for a in out['acks'] if a.get('id') == 'x'][-1]
    assert not ack['ok'] and 'dibatalkan' in ack['error'] and 1 <= ack['frames'] <= 2


def test_low_disk_refuses_before_writing(tmp_path):
    run_node(str(tmp_path / 'cap'), min_free_gb=100000.0)
    cam = spawn(CAMERA, ROBOT, 10, 0)
    assert cam.wait_line('FRAME', 20)
    out = client(12, dict(cmd='capture', id='d', mission='M1', plant_id='P1', count=1))
    ack = [a for a in out['acks'] if a.get('id') == 'd'][-1]
    assert not ack['ok'] and 'ruang disk' in ack['error'] and cs.list_frames(str(tmp_path / 'cap'), 'M1') == []


def test_parse_sweep_fields_and_station_default():
    cmd, err = parse_command(json.dumps(dict(cmd='capture', mission='M1', plant_id='P1', sweep_id='sw1', view='atas', reference=False, tilt_deg=85)))
    assert err is None and cmd['sweep_id'] == 'sw1' and cmd['view'] == 'atas' and cmd['reference'] is False
    cmd2, _ = parse_command(json.dumps(dict(cmd='capture', mission='M1', plant_id='P1')))
    assert cmd2['sweep_id'] is None and cmd2['view'] is None and cmd2['reference'] is None


@pytest.mark.parametrize('extra', [dict(sweep_id='../x'), dict(sweep_id='a b'), dict(view=''), dict(view='x' * 40), dict(view=5), dict(reference='ya'), dict(reference=1)])
def test_parse_rejects_bad_sweep_fields(extra):
    cmd, err = parse_command(json.dumps(dict(cmd='capture', mission='M1', plant_id='P1', **extra)))
    assert cmd is None and err
