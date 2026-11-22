"""Relay perintah Nav2 SATU ARAH dari domain sandbox Nav2 (bawaan 2) ke domain robot (0), HANYA untuk penjaga perintah.

docs/saluran_perintah_terjaga.md: Nav2 berjalan di domain 2 supaya tidak bisa menerbitkan ke driver motor.  Satu-satunya jalur keluarnya adalah
relay ini, dengan daftar putih SATU topik:

    domain 2  /cmd_vel           (Twist, keluaran velocity_smoother Nav2)
        |   relay ini: hanya linear.x dan angular.z, nilai tak hingga/NaN dibuang
        v
    domain 0  /cmd_vel_nav_out   (Twist)  ->  nav_cmd_guard  ->  /auto/guarded_cmd  ->  teleop_tcp_client  ->  /cmd_vel

Relay TIDAK menerbitkan ke /cmd_vel di domain 0 dan TIDAK meneruskan apa pun dari domain 0 ke domain 2 (tidak ada jalur balik).

    ros2 run mrm1_mobile cmd_relay --ros-args -p src_domain:=2 -p dst_domain:=0
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from mrm1_mobile.domain_relay import _arg

SRC_TOPIC = '/cmd_vel'              # keluaran Nav2 di domain sandbox
DST_TOPIC = '/cmd_vel_nav_out'      # masukan penjaga di domain robot (BUKAN /cmd_vel)
QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)


def sanitize(msg):
    """Kembalikan Twist baru hanya berisi linear.x dan angular.z, atau None bila ada nilai tak hingga/NaN pada kedua field itu."""
    linear, angular = float(msg.linear.x), float(msg.angular.z)
    if not (math.isfinite(linear) and math.isfinite(angular)):
        return None
    out = Twist()
    out.linear.x = linear
    out.angular.z = angular
    return out


def main(args=None):
    ctx_dst = Context()
    rclpy.init(args=args, context=ctx_dst, domain_id=_arg(args, 'dst_domain', 0))
    ctx_src = Context()
    rclpy.init(args=args, context=ctx_src, domain_id=_arg(args, 'src_domain', 2))
    node_src = rclpy.create_node('cmd_relay_in', context=ctx_src)
    node_dst = rclpy.create_node('cmd_relay_out', context=ctx_dst)
    publisher = node_dst.create_publisher(Twist, DST_TOPIC, QOS)
    counts = {'diteruskan': 0, 'dibuang': 0}

    def forward(msg):
        clean = sanitize(msg)
        if clean is None:
            counts['dibuang'] += 1
            return
        counts['diteruskan'] += 1
        publisher.publish(clean)

    node_src.create_subscription(Twist, SRC_TOPIC, forward, QOS)
    node_dst.create_timer(10.0, lambda: node_dst.get_logger().info('cmd_relay 10 s terakhir (kumulatif): %s' % counts))
    executors = []
    for ctx, node in ((ctx_src, node_src), (ctx_dst, node_dst)):
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        executors.append(executor)
        threading.Thread(target=executor.spin, daemon=True).start()
    node_dst.get_logger().info('cmd_relay aktif: domain sandbox %s -> domain robot %s, satu arah, hanya %s -> %s'
                               % (_arg(args, 'src_domain', 2), _arg(args, 'dst_domain', 0), SRC_TOPIC, DST_TOPIC))
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        for executor in executors:          # hentikan spin dulu, baru tutup konteks (hindari abort saat keluar)
            executor.shutdown()
        time.sleep(0.2)
        for node in (node_src, node_dst):
            node.destroy_node()
        for ctx in (ctx_src, ctx_dst):
            rclpy.shutdown(context=ctx)


if __name__ == '__main__':
    main()
