"""Node perekam pasangan (pemindaian lidar, pose AMCL) NYATA untuk mengkalibrasi pose_refine (lihat pose_capture.py).

Hanya MEMBACA (tidak menerbitkan perintah gerak apa pun).  Merekam otomatis tiap kali robot berhenti >= settle_s dan sudah berpindah >= min_move_m
sejak rekaman terakhir, atau atas permintaan:

    ros2 service call /scan_pose_recorder/capture std_srvs/srv/Trigger          # rekam sekarang
    ros2 topic pub --once /scan_pose_recorder/label std_msgs/msg/String "{data: GHB-R2-01}"   # label untuk rekaman berikutnya (mis. stasiun)
    ros2 topic pub --once /scan_pose_recorder/truth std_msgs/msg/Float64MultiArray "{data: [x, y, yaw]}"   # hasil ukur meteran (opsional)

Topik bawaan = laptop (Nav2 nyata): /remote/scan, /remote/odom, /amcl_pose.  Jalankan di Jetson dengan scan_topic:=/scan odom_topic:=/odom.
"""
import collections
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from mrm1_mobile.pose_capture import SettleDetector, save_capture

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanPoseRecorder(Node):
    def __init__(self):
        super().__init__('scan_pose_recorder')
        d = self.declare_parameter
        scan_topic, odom_topic, amcl_topic = d('scan_topic', '/remote/scan').value, d('odom_topic', '/remote/odom').value, d('amcl_topic', '/amcl_pose').value
        self.out_dir = os.path.expanduser(d('out_dir', '~/mrm1_ws/hasil/pose_validation').value)
        self.map_yaml = d('map_yaml', '/home/ais/mrm1_ws/maps/peta_Greenhouse.yaml').value
        self.auto = bool(d('auto_capture', True).value)
        self.k = int(d('scans_per_capture', 5).value)
        self.max_amcl_sd = float(d('auto_max_amcl_sd_m', 0.5).value)
        self.detector = SettleDetector(settle_s=float(d('settle_s', 3.0).value), min_move_m=float(d('min_move_m', 0.30).value))
        self.scans = collections.deque(maxlen=max(self.k * 2, 10))
        self.meta = None
        self.odom = None
        self.amcl = None
        self.amcl_stamp = None
        self.scan_stamp = None
        self.label = ''
        self.truth = None
        self.count = 0
        self.create_subscription(LaserScan, scan_topic, self._scan, SENSOR_QOS)
        self.create_subscription(Odometry, odom_topic, self._odom, SENSOR_QOS)
        # AMCL menerbitkan /amcl_pose dengan durabilitas transient_local dan HANYA saat memperbarui; tanpa QoS yang sama perekam yang baru menyala
        # saat robot diam tidak pernah menerima pose terakhir.
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, amcl_topic, self._amcl, amcl_qos)
        self.create_subscription(String, '~/label', lambda m: setattr(self, 'label', m.data), 10)
        self.create_subscription(Float64MultiArray, '~/truth', self._truth, 10)
        self.create_service(Trigger, '~/capture', self._service)
        self.get_logger().info(f'scan_pose_recorder siap -> {self.out_dir} (auto={self.auto}; scan={scan_topic} odom={odom_topic} amcl={amcl_topic}). Hanya membaca.')

    def _scan(self, msg):
        self.scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.meta = dict(angle_min=msg.angle_min, angle_increment=msg.angle_increment, range_min=msg.range_min, range_max=msg.range_max)
        self.scans.append([r if math.isfinite(r) else math.inf for r in msg.ranges])

    def _odom(self, msg):
        p, t = msg.pose.pose, msg.twist.twist
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.auto and self.detector.update(time.monotonic(), t.linear.x, t.angular.z, self.odom[:2]):
            self._capture('auto')

    def _amcl(self, msg):
        c, p = msg.pose.covariance, msg.pose.pose
        self.amcl_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.amcl = [p.position.x, p.position.y, yaw_of(p.orientation), math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0)))]

    def _truth(self, msg):
        if len(msg.data) == 3 and all(math.isfinite(v) for v in msg.data):
            self.truth = list(msg.data)
            self.get_logger().info('truth (meteran) diterima untuk rekaman berikutnya: %s' % self.truth)

    def _service(self, _req, resp):
        ok, text = self._capture('manual')
        resp.success, resp.message = ok, text
        return resp

    def _capture(self, kind):
        if len(self.scans) < self.k or self.meta is None:
            text = 'pemindaian belum cukup (%d/%d)' % (len(self.scans), self.k)
            self.get_logger().warn('rekaman dibatalkan: ' + text)
            return False, text
        if kind == 'auto' and (self.amcl is None or self.amcl[3] > self.max_amcl_sd):
            self.get_logger().info('rekaman otomatis dilewati: AMCL belum ada atau sd > %.2f m' % self.max_amcl_sd)
            return False, 'AMCL belum baik'
        label = self.label or kind
        age = None if (self.amcl_stamp is None or self.scan_stamp is None) else self.scan_stamp - self.amcl_stamp
        path = save_capture(self.out_dir, label, list(self.scans)[-self.k:], self.meta, amcl=self.amcl, odom=self.odom, truth=self.truth, map_yaml=self.map_yaml, amcl_age_s=age)
        self.count += 1
        self.get_logger().info(f'rekaman #{self.count} ({kind}, label={label}, amcl={None if self.amcl is None else [round(v, 2) for v in self.amcl]}, umur AMCL={None if age is None else round(age, 1)} s) -> {path}')
        self.label, self.truth = '', None
        return True, path


def main(args=None):
    rclpy.init(args=args)
    node = ScanPoseRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
