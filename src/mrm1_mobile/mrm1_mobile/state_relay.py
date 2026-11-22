"""Relay SATU ARAH pose AMCL dari domain sandbox Nav2 (bawaan 2) ke domain robot (0): hanya /amcl_pose, hanya data (bukan perintah).

Penjaga perintah (nav_cmd_guard) dan perekam berjalan di domain 0 dan perlu pose AMCL untuk syarat ARM dan deteksi lompatan, sedangkan AMCL berjalan di
sandbox domain 2.  Relay ini satu-satunya jalan pose keluar; tidak ada jalur balik.  Durabilitas transient_local dipertahankan di kedua sisi karena AMCL
hanya menerbitkan saat memperbarui (penerima yang datang belakangan tetap menerima pose terakhir).

    ros2 run mrm1_mobile state_relay --ros-args -p src_domain:=2 -p dst_domain:=0
"""
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from mrm1_mobile.domain_relay import _arg

TOPIC = '/amcl_pose'
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main(args=None):
    ctx_dst = Context()
    rclpy.init(args=args, context=ctx_dst, domain_id=_arg(args, 'dst_domain', 0))
    ctx_src = Context()
    rclpy.init(args=args, context=ctx_src, domain_id=_arg(args, 'src_domain', 2))
    node_src = rclpy.create_node('state_relay_in', context=ctx_src)
    node_dst = rclpy.create_node('state_relay_out', context=ctx_dst)
    publisher = node_dst.create_publisher(PoseWithCovarianceStamped, TOPIC, QOS)
    count = [0]

    def forward(msg):
        count[0] += 1
        publisher.publish(msg)

    node_src.create_subscription(PoseWithCovarianceStamped, TOPIC, forward, QOS)
    node_dst.create_timer(30.0, lambda: node_dst.get_logger().info('state_relay: %d pose diteruskan (kumulatif)' % count[0]))
    executors = []
    for ctx, node in ((ctx_src, node_src), (ctx_dst, node_dst)):
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        executors.append(executor)
        threading.Thread(target=executor.spin, daemon=True).start()
    node_dst.get_logger().info('state_relay aktif: %s domain %s -> domain %s, satu arah, hanya data'
                               % (TOPIC, _arg(args, 'src_domain', 2), _arg(args, 'dst_domain', 0)))
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        for executor in executors:
            executor.shutdown()
        time.sleep(0.2)
        for node in (node_src, node_dst):
            node.destroy_node()
        for ctx in (ctx_src, ctx_dst):
            rclpy.shutdown(context=ctx)


if __name__ == '__main__':
    main()
