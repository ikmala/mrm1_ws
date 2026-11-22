"""Relay pembatalan goal SATU ARAH: domain robot (0) -> sandbox Nav2 (2).  docs/saluran_perintah_terjaga.md.

Penjaga (nav_cmd_guard, domain 0) menerbitkan /auto/cancel_goal (Empty) tiap TRIP, STOP, dan DISARM.  Sandbox Nav2 ada di domain 2, jadi sinyal itu tidak sampai ke Nav2
tanpa relay ini; tanpa pembatalan, goal lama bisa bergerak sendiri setelah penjaga di-ARM ulang.  Relay membatalkan SEMUA goal pada action Nav2 yang dipakai
(navigate_to_pose, navigate_through_poses, follow_waypoints) lewat layanan standar `_action/cancel_goal` dengan UUID nol.

    domain 0  /auto/cancel_goal  (Empty)  --relay-->  domain 2  /<aksi>/_action/cancel_goal  (CancelGoal, semua goal)
    domain 0  /auto/cancel_ack   (String JSON)  <--   hasil tiap pembatalan (jumlah goal yang dibatalkan per aksi, galat)

Sinyal keselamatan, jadi: percobaan ulang bila layanan belum siap atau jawaban tidak menyatakan sukses, dan hasil selalu dikonfirmasi lewat ack.  Tidak ada jalur balik
dan tidak ada topik lain yang diteruskan.

    ros2 run mrm1_mobile cancel_relay --ros-args -p src_domain:=0 -p dst_domain:=2
"""
import json
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

from mrm1_mobile.domain_relay import _arg

SIGNAL_TOPIC = '/auto/cancel_goal'
ACK_TOPIC = '/auto/cancel_ack'
GOALS_TOPIC = '/auto/nav_goals'      # jumlah goal Nav2 aktif, diterbitkan berkala (2 Hz) oleh relay yang berumur panjang; dibaca nav_session saat verifikasi ARM
ACTIONS = ('/navigate_to_pose', '/navigate_through_poses', '/follow_waypoints')
ATTEMPTS = 4
RETRY_S = 0.5
SERVICE_WAIT_S = 1.0
SETTLE_S = 2.0                      # waktu menunggu status goal berubah dari ACCEPTED/EXECUTING setelah permintaan batal
STATUS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)


def summarize(replies):
    """replies: {aksi: dict(ready=bool, code=int|None, canceling=int)}  ->  (jumlah dibatalkan, aksi_bermasalah)."""
    total, problems = 0, []
    for action, r in replies.items():
        if not r.get('ready'):
            continue                                   # aksi tidak ada di sandbox ini (mis. waypoint follower mati): bukan masalah
        # return_code: 0 = ERROR_NONE, 2 = ERROR_UNKNOWN_GOAL_ID (tidak ada goal aktif, wajar), 3 = ERROR_GOAL_TERMINATED (sudah selesai, wajar);
        # 1 = ERROR_REJECTED (Nav2 MENOLAK pembatalan) dan tanpa jawaban sama sekali adalah MASALAH.
        # Jawaban layanan saja TIDAK cukup: server yang menolak pembatalan "batalkan semua" tetap menjawab ERROR_NONE dengan daftar kosong, sama dengan
        # "tidak ada goal aktif".  Karena itu status goal yang sebenarnya (`active` = jumlah goal masih ACCEPTED/EXECUTING setelah pembatalan) ikut menentukan.
        if r.get('code') not in (0, 2, 3) or int(r.get('active', 0)) > 0:
            problems.append(action)
        else:
            total += int(r.get('canceling', 0))
    return total, problems


class CancelRelay:
    def __init__(self, args=None):
        self.ctx_src, self.ctx_dst = Context(), Context()
        rclpy.init(args=args, context=self.ctx_dst, domain_id=_arg(args, 'dst_domain', 2))
        rclpy.init(args=args, context=self.ctx_src, domain_id=_arg(args, 'src_domain', 0))
        self.node_src = rclpy.create_node('cancel_relay_in', context=self.ctx_src)
        self.node_dst = rclpy.create_node('cancel_relay_out', context=self.ctx_dst)
        self.clients = {a: self.node_dst.create_client(CancelGoal, a + '/_action/cancel_goal') for a in ACTIONS}
        self.ack = self.node_src.create_publisher(String, ACK_TOPIC, 10)
        self.goals_pub = self.node_src.create_publisher(String, GOALS_TOPIC, 10)
        self.started = time.monotonic()
        self.node_src.create_timer(0.5, self._publish_goals)
        self.statuses = {a: None for a in ACTIONS}          # None = belum pernah ada status (aksi belum dipakai)
        for action in ACTIONS:
            self.node_dst.create_subscription(GoalStatusArray, action + '/_action/status', lambda m, a=action: self.statuses.__setitem__(a, [g.status for g in m.status_list]), STATUS_QOS)
        self.node_src.create_subscription(Empty, SIGNAL_TOPIC, self._on_signal, 10)
        self._busy = threading.Lock()
        self._pending = False
        self.count = dict(signals=0, canceled=0, failures=0)
        self.node_src.create_timer(30.0, lambda: self.node_src.get_logger().info('cancel_relay: %s' % self.count))
        self.executors = []
        for ctx, node in ((self.ctx_src, self.node_src), (self.ctx_dst, self.node_dst)):
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            self.executors.append(executor)
            threading.Thread(target=executor.spin, daemon=True).start()

    def _on_signal(self, _msg):
        self.count['signals'] += 1
        self._pending = True                       # sinyal yang datang saat pembatalan berjalan memicu satu putaran lagi (digabung)
        threading.Thread(target=self._drain, daemon=True).start()

    def _drain(self):
        if not self._busy.acquire(blocking=False):
            return
        try:
            while self._pending:
                self._pending = False
                self._cancel_all()
        finally:
            self._busy.release()

    def _publish_goals(self):
        # Pembacaan status oleh peserta singkat tidak bisa dipercaya (penemuan DDS bisa lambat, 'tidak ada pesan' tampak seperti 'tidak ada goal').  Relay ini
        # berlangganan sejak sesi mulai, jadi hitungannya yang dipakai verifikasi ARM; tidak ada pesan segar dari sini = ARM ditolak (gagal-tertutup).
        live = {a: self._live(a) for a in ACTIONS}
        servers = {a: bool(self.clients[a].service_is_ready()) for a in ACTIONS}
        body = dict(t=time.time(), live=sum(live.values()), actions=live, servers=servers, uptime_s=round(time.monotonic() - self.started, 1))
        self.goals_pub.publish(String(data=json.dumps(body)))

    def _live(self, action):
        status = self.statuses.get(action)
        return 0 if status is None else sum(1 for st in status if st in LIVE)

    def _cancel_all(self):
        t0 = time.monotonic()
        replies = {}
        for attempt in range(1, ATTEMPTS + 1):
            futures = {}
            for action, client in self.clients.items():
                if client.wait_for_service(timeout_sec=SERVICE_WAIT_S if attempt == 1 else 0.2):
                    futures[action] = client.call_async(CancelGoal.Request())      # goal_info nol = batalkan semua goal
                else:
                    replies[action] = dict(ready=False)
            for action, future in futures.items():
                end = time.monotonic() + 2.0
                while not future.done() and time.monotonic() < end:
                    time.sleep(0.01)
                result = future.result() if future.done() else None
                replies[action] = dict(ready=True, code=None if result is None else int(result.return_code),
                                       canceling=0 if result is None else len(result.goals_canceling))
            end = time.monotonic() + SETTLE_S                      # tunggu status goal benar-benar berubah, bukan percaya jawaban layanan
            while time.monotonic() < end and any(self._live(a) for a in futures):
                time.sleep(0.05)
            for action in futures:
                replies[action]['active'] = self._live(action)
            total, problems = summarize(replies)
            if not problems:
                break
            time.sleep(RETRY_S)
        total, problems = summarize(replies)
        self.count['canceled'] += total
        self.count['failures'] += len(problems)
        body = dict(t=time.time(), canceled=total, problems=problems, attempts=attempt, seconds=round(time.monotonic() - t0, 2),
                    actions={a: r for a, r in replies.items()})
        self.ack.publish(String(data=json.dumps(body)))
        log = self.node_src.get_logger()
        (log.error if problems else log.info)('pembatalan: %d goal dibatalkan, masalah=%s, percobaan=%d' % (total, problems, attempt))

    def shutdown(self):
        for executor in self.executors:
            executor.shutdown()
        time.sleep(0.2)
        for node in (self.node_src, self.node_dst):
            node.destroy_node()
        for ctx in (self.ctx_src, self.ctx_dst):
            rclpy.shutdown(context=ctx)


def main(args=None):
    relay = CancelRelay(args)
    relay.node_src.get_logger().info('cancel_relay aktif: %s domain %s -> pembatalan semua goal %s di domain %s, satu arah'
                                     % (SIGNAL_TOPIC, _arg(args, 'src_domain', 0), ', '.join(ACTIONS), _arg(args, 'dst_domain', 2)))
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        relay.shutdown()


if __name__ == '__main__':
    main()
