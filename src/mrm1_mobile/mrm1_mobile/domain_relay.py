"""Relay SATU ARAH data sensor dari domain ROS robot (bawaan 0) ke domain sandbox Nav2.

Dipakai oleh rancangan "otonom di Jetson" (docs/arsitektur_jetson_otonom.md, tahap P1): Nav2 berjalan di domain terpisah supaya
TIDAK PERNAH bisa menerbitkan /cmd_vel ke driver motor di domain robot.  Relay hanya MENERIMA dari domain asal dan MENERBITKAN
ke domain tujuan; tidak ada jalur balik (tidak ada subscriber di domain tujuan yang meneruskan ke domain asal).

    ros2 run mrm1_mobile domain_relay --ros-args -p src_domain:=0 -p dst_domain:=2
"""
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
TF_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=100)
TOPICS = (('/scan', LaserScan, SENSOR_QOS), ('/odom', Odometry, SENSOR_QOS), ('/tf', TFMessage, TF_QOS))


def main(args=None):
    src = dst = None
    # Parameter dibaca dari argumen ROS lewat node sementara di domain tujuan.
    ctx_dst = Context()
    rclpy.init(args=args, context=ctx_dst, domain_id=_arg(args, 'dst_domain', 2))
    ctx_src = Context()
    rclpy.init(args=args, context=ctx_src, domain_id=_arg(args, 'src_domain', 0))
    node_src = rclpy.create_node('domain_relay_in', context=ctx_src)
    node_dst = rclpy.create_node('domain_relay_out', context=ctx_dst)
    counts = {name: 0 for name, _, _ in TOPICS}
    for name, msg_type, qos in TOPICS:
        publisher = node_dst.create_publisher(msg_type, name, qos)

        def forward(msg, publisher=publisher, name=name):
            counts[name] += 1
            publisher.publish(msg)
        node_src.create_subscription(msg_type, name, forward, qos)
    node_dst.create_timer(10.0, lambda: node_dst.get_logger().info(
        'relay (%s -> domain tujuan) pesan 10 s terakhir: %s' % ('domain asal', counts)))
    for ctx, node in ((ctx_src, node_src), (ctx_dst, node_dst)):
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
    node_dst.get_logger().info('domain_relay aktif: domain asal -> domain tujuan, satu arah (/scan /odom /tf)')
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        for ctx in (ctx_src, ctx_dst):
            rclpy.shutdown(context=ctx)


def _arg(args, key, default):
    """Ambil `-p key:=value` dari argumen baris perintah (tanpa membuat node dulu)."""
    import sys
    argv = list(args if args is not None else sys.argv)
    for i, token in enumerate(argv):
        if token == '-p' and i + 1 < len(argv) and argv[i + 1].startswith(key + ':='):
            return int(argv[i + 1].split(':=', 1)[1])
    return default


if __name__ == '__main__':
    main()
