"""state_relay: pose AMCL satu arah (sandbox domain 2 -> domain robot 0).  Uji dua domain ROS sungguhan (loopback), dengan kontrol positif."""
import json
import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest

SRC, DST = 73, 72
ENV = dict(os.environ, ROS_LOCALHOST_ONLY='1')

TALK_ONCE = textwrap.dedent('''
    import sys, time, rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    domain, topic = int(sys.argv[1]), sys.argv[2]
    rclpy.init(domain_id=domain); n = rclpy.create_node('talk_%d' % domain)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = n.create_publisher(PoseWithCovarianceStamped, topic, qos)
    time.sleep(2.0)
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x = float(sys.argv[3]); m.pose.covariance[0] = 0.01
    pub.publish(m)
    end = time.time() + float(sys.argv[4])               # tetap hidup agar pose latched tersedia untuk penerima yang datang belakangan
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
''')

LISTEN = textwrap.dedent('''
    import sys, time, json, rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    domain, topic, secs = int(sys.argv[1]), sys.argv[2], float(sys.argv[3])
    rclpy.init(domain_id=domain); n = rclpy.create_node('listen_%d_%s' % (domain, topic.strip('/')))
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    got = []
    n.create_subscription(PoseWithCovarianceStamped, topic, lambda m: got.append(m.pose.pose.position.x), qos)
    end = time.time() + secs
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    print(json.dumps(got))
''')


def _py(code, *args):
    return subprocess.Popen([sys.executable, '-c', code, *map(str, args)], env=ENV, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)


@pytest.fixture()
def relay():
    proc = subprocess.Popen([sys.executable, '-m', 'mrm1_mobile.state_relay', '--ros-args', '-p', f'src_domain:={SRC}', '-p', f'dst_domain:={DST}'],
                            env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3.0)
    yield proc
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        proc.kill()
    assert proc.returncode in (0, -signal.SIGINT), f'relay keluar tidak bersih: {proc.returncode}'


def test_pose_reaches_robot_domain_including_late_subscriber(relay):
    talker = _py(TALK_ONCE, SRC, '/amcl_pose', 1.25, 14)
    time.sleep(6.0)                                              # penerima datang SETELAH pose diterbitkan
    got = json.loads(_py(LISTEN, DST, '/amcl_pose', 6).communicate(timeout=40)[0].strip().splitlines()[-1])
    talker.wait(timeout=30)
    assert got and got[0] == 1.25


def test_no_reverse_path_and_other_topics_not_relayed(relay):
    control = _py(LISTEN, DST, '/amcl_pose', 14)
    back = _py(LISTEN, SRC, '/amcl_pose_balik', 14)
    other = _py(LISTEN, DST, '/amcl_pose_lain', 14)
    time.sleep(1.0)
    t1 = _py(TALK_ONCE, SRC, '/amcl_pose', 2.5, 10)                # kontrol positif
    t2 = _py(TALK_ONCE, DST, '/amcl_pose_balik', 7.5, 10)           # dari domain robot: tidak boleh sampai ke sandbox
    t3 = _py(TALK_ONCE, SRC, '/amcl_pose_lain', 4.5, 10)            # topik lain di sandbox: tidak boleh diteruskan
    res = [json.loads(p.communicate(timeout=60)[0].strip().splitlines()[-1]) for p in (control, back, other)]
    for t in (t1, t2, t3):
        t.wait(timeout=30)
    assert res[0] and res[0][0] == 2.5, 'kontrol positif gagal: relay tidak hidup, tes ini tidak bermakna'
    assert res[1] == [] and res[2] == []
