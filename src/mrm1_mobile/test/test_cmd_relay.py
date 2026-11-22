"""cmd_relay: relay perintah Nav2 satu arah (domain sandbox -> domain robot).  Bagian murni + uji dua domain ROS sungguhan (loopback)."""
import json
import math
import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest
from geometry_msgs.msg import Twist

from mrm1_mobile.cmd_relay import sanitize


def _twist(lx=0.0, az=0.0, ly=0.0, lz=0.0, ax=0.0, ay=0.0):
    t = Twist()
    t.linear.x, t.linear.y, t.linear.z = lx, ly, lz
    t.angular.x, t.angular.y, t.angular.z = ax, ay, az
    return t


def test_sanitize_keeps_only_planar_fields():
    out = sanitize(_twist(0.2, 0.3, ly=5.0, lz=6.0, ax=7.0, ay=8.0))
    assert (out.linear.x, out.angular.z) == (0.2, 0.3)
    assert (out.linear.y, out.linear.z, out.angular.x, out.angular.y) == (0.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize('lx,az', [(math.nan, 0.0), (0.0, math.nan), (math.inf, 0.0), (0.0, -math.inf)])
def test_sanitize_drops_non_finite(lx, az):
    assert sanitize(_twist(lx, az)) is None


# ----------------------------------------------------------------------------- dua domain ROS sungguhan
SRC, DST = 71, 70
ENV = dict(os.environ, ROS_LOCALHOST_ONLY='1')

LISTEN = textwrap.dedent('''
    import json, sys, time, rclpy
    from geometry_msgs.msg import Twist
    domain, topic, seconds = int(sys.argv[1]), sys.argv[2], float(sys.argv[3])
    rclpy.init(domain_id=domain)
    n = rclpy.create_node('listener_%d_%s' % (domain, topic.strip('/').replace('/', '_')))
    got = []
    n.create_subscription(Twist, topic, lambda m: got.append((m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z)), 10)
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    print(json.dumps(got))
''')

TALK = textwrap.dedent('''
    import sys, time, math, rclpy
    from geometry_msgs.msg import Twist
    domain, topic, seconds = int(sys.argv[1]), sys.argv[2], float(sys.argv[3])
    values = [float(v) for v in sys.argv[4:6]]
    extra = len(sys.argv) > 6
    rclpy.init(domain_id=domain)
    n = rclpy.create_node('talker_%d_%s' % (domain, topic.strip('/').replace('/', '_')))
    pub = n.create_publisher(Twist, topic, 10)
    end = time.time() + seconds
    while time.time() < end:
        m = Twist()
        m.linear.x, m.angular.z = values
        if extra:
            m.linear.y, m.linear.z, m.angular.x, m.angular.y = 9.0, 9.0, 9.0, 9.0
        pub.publish(m)
        time.sleep(0.05)
''')


def _py(code, *args):
    return subprocess.Popen([sys.executable, '-c', code, *map(str, args)], env=ENV, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)


@pytest.fixture()
def relay():
    proc = subprocess.Popen([sys.executable, '-m', 'mrm1_mobile.cmd_relay', '--ros-args', '-p', f'src_domain:={SRC}', '-p', f'dst_domain:={DST}'],
                            env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3.0)
    yield proc
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        proc.kill()
    assert proc.returncode in (0, -signal.SIGINT), f'relay keluar tidak bersih: {proc.returncode}'


def _scenario(listeners, talkers, listen_s=12.0, talk_s=8.0):
    """Jalankan semua pendengar (domain, topik) dan pembicara (domain, topik, (lx, az), extra) bersamaan; kembalikan hasil tiap pendengar."""
    procs = [_py(LISTEN, d, topic, listen_s) for d, topic in listeners]
    time.sleep(2.0)
    talk = [_py(TALK, d, topic, talk_s, *values, *(['extra'] if extra else [])) for d, topic, values, extra in talkers]
    results = [json.loads(p.communicate(timeout=listen_s + 20)[0].strip().splitlines()[-1]) for p in procs]
    for p in talk:
        p.wait(timeout=20)
    return results


CONTROL_TALK = (SRC, '/cmd_vel', (0.15, 0.3), True)            # kontrol positif: pasti harus lewat
CONTROL_LISTEN = (DST, '/cmd_vel_nav_out')


def test_forwards_nav_output_to_guard_input_only_planar(relay):
    (got,) = _scenario([CONTROL_LISTEN], [CONTROL_TALK])
    assert got, 'tidak ada pesan yang diteruskan'
    assert all(tuple(m) == (0.15, 0.0, 0.0, 0.0, 0.0, 0.3) for m in got)


def test_never_publishes_to_robot_cmd_vel(relay):
    control, on_cmd_vel = _scenario([CONTROL_LISTEN, (DST, '/cmd_vel')], [CONTROL_TALK])
    assert control, 'kontrol positif gagal: relay tidak hidup, tes ini tidak bermakna'
    assert on_cmd_vel == []


def test_no_reverse_path(relay):
    control, back_cmd_vel, back_nav_out = _scenario(
        [CONTROL_LISTEN, (SRC, '/cmd_vel'), (SRC, '/cmd_vel_nav_out')],
        [CONTROL_TALK, (DST, '/cmd_vel_nav_out', (0.2, 0.0), False)])
    assert control, 'kontrol positif gagal: relay tidak hidup, tes ini tidak bermakna'
    # /cmd_vel di domain asal hanya boleh berisi pesan pembicara asli sendiri (0.15, 0.3), tidak ada (0.2, 0.0) dari domain robot
    assert all(m[0] == 0.15 for m in back_cmd_vel)
    assert back_nav_out == []


def test_other_topics_not_relayed(relay):
    control, other = _scenario([CONTROL_LISTEN, (DST, '/cmd_vel_teleop')], [CONTROL_TALK, (SRC, '/cmd_vel_teleop', (0.2, 0.0), False)])
    assert control, 'kontrol positif gagal: relay tidak hidup, tes ini tidak bermakna'
    assert other == []
