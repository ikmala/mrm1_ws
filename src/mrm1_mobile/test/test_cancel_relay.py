"""cancel_relay: pembatalan goal satu arah (domain robot -> sandbox Nav2).  Server aksi NavigateToPose palsu di domain sandbox, relay sungguhan di antara dua domain."""
import json
import os
import queue
import signal
import subprocess
import sys
import textwrap
import threading
import time

import pytest

from mrm1_mobile.cancel_relay import summarize

ROBOT, SANDBOX = 81, 82
ENV = dict(os.environ, ROS_LOCALHOST_ONLY='1')


# ----------------------------------------------------------------------------- bagian murni
def test_summarize_counts_canceled_and_ignores_missing_actions():
    replies = {'/navigate_to_pose': dict(ready=True, code=0, canceling=2), '/navigate_through_poses': dict(ready=False),
               '/follow_waypoints': dict(ready=True, code=2, canceling=0)}
    assert summarize(replies) == (2, [])


@pytest.mark.parametrize('code', [1, None])
def test_summarize_flags_rejected_or_unanswered_cancel(code):
    total, problems = summarize({'/navigate_to_pose': dict(ready=True, code=code, canceling=0)})
    assert problems == ['/navigate_to_pose']


def test_summarize_flags_goal_still_live_even_if_service_said_ok():
    """Server yang menolak pembatalan menjawab ERROR_NONE dengan daftar kosong; hanya status goal yang membongkarnya."""
    total, problems = summarize({'/navigate_to_pose': dict(ready=True, code=0, canceling=0, active=1)})
    assert problems == ['/navigate_to_pose'] and total == 0


def test_summarize_no_goal_and_terminated_are_normal():
    assert summarize({'/a': dict(ready=True, code=2, canceling=0), '/b': dict(ready=True, code=3, canceling=0)}) == (0, [])


# ----------------------------------------------------------------------------- skrip pembantu
SERVER = textwrap.dedent('''
    import sys, time, rclpy
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from nav2_msgs.action import NavigateToPose
    domain, reject = int(sys.argv[1]), sys.argv[2] == 'reject'
    rclpy.init(domain_id=domain)
    n = Node('fake_nav2')
    def execute(gh):
        end = time.time() + 40
        while time.time() < end:
            if gh.is_cancel_requested:
                gh.canceled(); return NavigateToPose.Result()
            time.sleep(0.05)
        gh.succeed(); return NavigateToPose.Result()
    ActionServer(n, NavigateToPose, 'navigate_to_pose', execute,
                 cancel_callback=lambda g: CancelResponse.REJECT if reject else CancelResponse.ACCEPT)
    print('SERVER_READY', flush=True)
    MultiThreadedExecutor(num_threads=4).add_node(n)
    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(n); ex.spin()
''')

CLIENT = textwrap.dedent('''
    import sys, time, rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from nav2_msgs.action import NavigateToPose
    domain, wait_s = int(sys.argv[1]), float(sys.argv[2])
    rclpy.init(domain_id=domain)
    n = Node('fake_client')
    c = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    assert c.wait_for_server(timeout_sec=15)
    fut = c.send_goal_async(NavigateToPose.Goal())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    gh = fut.result()
    print('ACCEPTED' if gh.accepted else 'REFUSED', flush=True)
    res = gh.get_result_async()
    end = time.time() + wait_s
    while time.time() < end and not res.done():
        rclpy.spin_once(n, timeout_sec=0.1)
    print('STATUS %s' % (res.result().status if res.done() else 'NONE'), flush=True)
''')

EMIT = textwrap.dedent('''
    import sys, time, rclpy
    from std_msgs.msg import Empty
    domain, topic, count = int(sys.argv[1]), sys.argv[2], int(sys.argv[3])
    rclpy.init(domain_id=domain)
    n = rclpy.create_node('emit_%s' % topic.strip('/').replace('/', '_'))
    p = n.create_publisher(Empty, topic, 10)
    time.sleep(2.0)
    for _ in range(count):
        p.publish(Empty()); time.sleep(0.3)
''')

ACKS = textwrap.dedent('''
    import sys, time, json, rclpy
    from std_msgs.msg import String
    domain, secs = int(sys.argv[1]), float(sys.argv[2])
    rclpy.init(domain_id=domain)
    n = rclpy.create_node('ack_listener')
    got = []
    n.create_subscription(String, '/auto/cancel_ack', lambda m: got.append(json.loads(m.data)), 10)
    end = time.time() + secs
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    print(json.dumps(got))
''')


ALL = []                                                    # semua proses pembantu; dibersihkan otomatis sesudah tiap tes (juga saat tes gagal)


class Proc:
    def __init__(self, code, *args):
        ALL.append(self)
        self.p = subprocess.Popen([sys.executable, '-u', '-c', code, *map(str, args)], env=ENV, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.q = queue.Queue()
        threading.Thread(target=lambda: [self.q.put(line.strip()) for line in self.p.stdout], daemon=True).start()

    def wait_line(self, text, timeout):
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            if line.startswith(text):
                return line
        return None

    def stop(self):
        if self.p.poll() is None:
            self.p.kill()


@pytest.fixture(autouse=True)
def _cleanup_helpers():
    yield
    for proc in ALL:
        proc.stop()
    ALL.clear()


@pytest.fixture()
def relay():
    proc = subprocess.Popen([sys.executable, '-m', 'mrm1_mobile.cancel_relay', '--ros-args', '-p', f'src_domain:={ROBOT}', '-p', f'dst_domain:={SANDBOX}'],
                            env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3.0)
    yield proc
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        proc.kill()
    assert proc.returncode in (0, -signal.SIGINT), f'relay keluar tidak bersih: {proc.returncode}'


def _acks(listener):
    line = listener.wait_line('[', 60)                       # pendengar mencetak SATU daftar JSON di akhir
    assert line is not None, 'pendengar ack tidak mencetak hasil'
    return json.loads(line)


def test_cancel_signal_cancels_an_active_goal_and_acknowledges(relay):
    server = Proc(SERVER, SANDBOX, 'accept')
    assert server.wait_line('SERVER_READY', 20)
    listener = Proc(ACKS, ROBOT, 20)
    client = Proc(CLIENT, SANDBOX, 25)
    assert client.wait_line('ACCEPTED', 20), 'goal tidak diterima server palsu'
    time.sleep(1.0)
    emit = Proc(EMIT, ROBOT, '/auto/cancel_goal', 1)
    status = client.wait_line('STATUS', 20)
    acks = _acks(listener)
    for p in (server, client, emit):
        p.stop()
    assert status == 'STATUS 5', f'goal harus CANCELED (5), dapat: {status}'
    assert any(a['canceled'] >= 1 and not a['problems'] for a in acks), acks


def test_rejected_cancel_is_reported_as_a_problem_with_retries(relay):
    server = Proc(SERVER, SANDBOX, 'reject')
    assert server.wait_line('SERVER_READY', 20)
    listener = Proc(ACKS, ROBOT, 22)
    client = Proc(CLIENT, SANDBOX, 14)
    assert client.wait_line('ACCEPTED', 20)
    time.sleep(1.0)
    emit = Proc(EMIT, ROBOT, '/auto/cancel_goal', 1)
    acks = _acks(listener)
    for p in (server, client, emit):
        p.stop()
    assert acks and any('/navigate_to_pose' in a['problems'] and a['attempts'] == 4 for a in acks), acks


def test_no_active_goal_is_not_a_problem_and_relay_survives_repeats(relay):
    server = Proc(SERVER, SANDBOX, 'accept')
    assert server.wait_line('SERVER_READY', 20)
    listener = Proc(ACKS, ROBOT, 18)
    emit = Proc(EMIT, ROBOT, '/auto/cancel_goal', 3)             # tiga sinyal beruntun
    acks = _acks(listener)
    for p in (server, emit):
        p.stop()
    assert acks and all(not a['problems'] and a['canceled'] == 0 for a in acks), acks
    assert relay.poll() is None


def test_without_nav2_running_cancel_does_not_fail_or_crash(relay):
    listener = Proc(ACKS, ROBOT, 14)
    emit = Proc(EMIT, ROBOT, '/auto/cancel_goal', 1)
    acks = _acks(listener)
    emit.stop()
    assert acks and all(a['problems'] == [] for a in acks), acks      # tidak ada Nav2 = tidak ada yang dibatalkan, bukan kegagalan
    assert relay.poll() is None


def test_other_topics_do_not_cancel_goals(relay):
    server = Proc(SERVER, SANDBOX, 'accept')
    assert server.wait_line('SERVER_READY', 20)
    client = Proc(CLIENT, SANDBOX, 8)
    assert client.wait_line('ACCEPTED', 20)
    emit = Proc(EMIT, ROBOT, '/auto/bukan_pembatalan', 3)
    status = client.wait_line('STATUS', 12)
    for p in (server, client, emit):
        p.stop()
    assert status == 'STATUS NONE', f'goal tidak boleh berubah oleh topik lain: {status}'


GOALS = textwrap.dedent('''
    import sys, time, json, rclpy
    from std_msgs.msg import String
    domain, secs = int(sys.argv[1]), float(sys.argv[2])
    rclpy.init(domain_id=domain)
    n = rclpy.create_node('goals_listener')
    got = []
    n.create_subscription(String, '/auto/nav_goals', lambda m: got.append((time.time(), json.loads(m.data))), 10)
    end = time.time() + secs
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    print(json.dumps([[t, g['live'], g['servers'], g['uptime_s']] for t, g in got]))
''')


def test_relay_publishes_live_goal_count_for_arm_verification(relay):
    server = Proc(SERVER, SANDBOX, 'accept')
    assert server.wait_line('SERVER_READY', 20)
    listener = Proc(GOALS, ROBOT, 24)
    time.sleep(8.0)                                                  # relay sudah berumur panjang dan sudah melihat server
    client = Proc(CLIENT, SANDBOX, 20)
    assert client.wait_line('ACCEPTED', 20)
    time.sleep(3.0)
    emit = Proc(EMIT, ROBOT, '/auto/cancel_goal', 1)
    assert client.wait_line('STATUS', 20) == 'STATUS 5'
    line = listener.wait_line('[', 40)
    rows = json.loads(line)
    live_counts = [r[1] for r in rows]
    assert 1 in live_counts and live_counts[-1] == 0, live_counts      # terlihat 1 saat goal berjalan, lalu 0 setelah dibatalkan
    assert any(r[2].get('/navigate_to_pose') for r in rows) and rows[-1][3] > 8.0
