"""Node ROS penjaga perintah Nav2 -> motor (docs/saluran_perintah_terjaga.md, tahap T1).

Semua keputusan keselamatan ada di `NavGuardLogic` (murni, teruji); node ini hanya menyuapkan data dan menerbitkan keluarannya:

  masuk : /scan /odom /cmd_vel_nav_out (perintah Nav2) /amcl_pose /auto/operator (JSON) /auto/manual_active (Bool)
  keluar: /auto/guarded_cmd (Twist, SELALU diterbitkan; nol bila tidak ACTIVE) /auto/guard_state (JSON) /auto/cancel_goal (Empty)

`/auto/operator` JSON: {"type": "heartbeat", "session": "...", "counter": 12} | {"type": "arm"} | {"type": "disarm"} | {"type": "stop"}
                       | {"type": "goal_done"}
Penerbit ke topik motor dicek lewat NAMA node: penerbit di luar daftar `allowed_motor_publishers` membuat ARM ditolak atau TRIP.
"""
import dataclasses
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String

from mrm1_mobile.nav_guard_logic import ACTIVE, GuardConfig, NavGuardLogic

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=5)
CONE = math.radians(25.0)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_sectors(msg):
    """Jarak terdekat di empat kerucut (depan, belakang, kiri, kanan); inf bila kerucut tidak tertutup lidar."""
    best = {'front': math.inf, 'rear': math.inf, 'left': math.inf, 'right': math.inf}
    centres = {'front': 0.0, 'rear': math.pi, 'left': math.pi / 2, 'right': -math.pi / 2}
    for i, r in enumerate(msg.ranges):
        if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
            continue
        a = msg.angle_min + i * msg.angle_increment
        for name, c in centres.items():
            if abs(_wrap(a - c)) <= CONE and r < best[name]:
                best[name] = r
    return best


class NavCmdGuard(Node):
    def __init__(self):
        super().__init__('nav_cmd_guard')
        d = self.declare_parameter
        self.nav_cmd_topic = d('nav_cmd_topic', '/cmd_vel_nav_out').value
        self.scan_topic = d('scan_topic', '/scan').value
        self.odom_topic = d('odom_topic', '/odom').value
        self.amcl_topic = d('amcl_topic', '/amcl_pose').value
        self.out_topic = d('out_cmd_topic', '/auto/guarded_cmd').value
        self.motor_topic = d('motor_topic', '/cmd_vel').value
        self.allowed = set(d('allowed_motor_publishers', ['teleop_tcp_client', 'mrm1_web_gateway']).value)
        overrides = {}
        for field in dataclasses.fields(GuardConfig):          # setiap ambang dapat ditimpa lewat parameter
            default = getattr(GuardConfig(), field.name)
            value = d(field.name, default).value
            if value != default:
                overrides[field.name] = type(default)(value)
        # jam: 'monotonic' (robot nyata, kebal lompatan jam sistem) atau 'ros' (simulasi: ikut use_sim_time sehingga RTF < 1 tetap benar)
        source = d('clock_source', 'monotonic').value
        clock = (lambda: self.get_clock().now().nanoseconds * 1e-9) if source == 'ros' else time.monotonic
        self.logic = NavGuardLogic(GuardConfig(**overrides), clock)
        self.required = GuardConfig(**overrides).required_cmd_vel_publishers

        self.create_subscription(LaserScan, self.scan_topic, self._scan, SENSOR_QOS)
        self.create_subscription(Odometry, self.odom_topic, self._odom, SENSOR_QOS)
        self.create_subscription(Twist, self.nav_cmd_topic, self._nav_cmd, 10)
        self.create_subscription(PoseWithCovarianceStamped, self.amcl_topic, self._amcl, 10)
        self.create_subscription(String, '/auto/operator', self._operator, 10)
        self.create_subscription(Bool, '/auto/manual_active', lambda m: self.logic.note_manual_control(m.data), 10)
        self.pub_cmd = self.create_publisher(Twist, self.out_topic, 10)
        self.pub_state = self.create_publisher(String, '/auto/guard_state', 10)
        self.pub_cancel = self.create_publisher(Empty, '/auto/cancel_goal', 10)
        self._ticks = 0
        self._reply = ''
        self.create_timer(0.05, self._tick)
        self.get_logger().info(f'nav_cmd_guard siap: DISARMED. Nav2 {self.nav_cmd_topic} -> {self.out_topic}; penerbit motor yang diizinkan '
                               f'di {self.motor_topic}: {sorted(self.allowed)}')

    # --- masukan
    def _scan(self, msg):
        s = scan_sectors(msg)
        self.logic.note_scan(s['front'], s['rear'], s['left'], s['right'])

    def _odom(self, msg):
        self.logic.note_odom(msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _nav_cmd(self, msg):
        self.logic.note_nav_cmd(msg.linear.x, msg.angular.z)

    def _amcl(self, msg):
        c, q = msg.pose.covariance, msg.pose.pose.orientation
        yaw = math.degrees(2.0 * math.atan2(q.z, q.w))
        self.logic.note_amcl(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, math.sqrt(max(c[0], c[7], 0.0)),
                             math.degrees(math.sqrt(max(c[35], 0.0))))

    def _operator(self, msg):
        try:
            data = json.loads(msg.data)
            kind = data.get('type')
        except (ValueError, AttributeError):
            self._reply = 'JSON tidak valid'
            return
        if kind == 'heartbeat':
            ok, text = self.logic.heartbeat(str(data.get('session', '')), data.get('counter'))
        elif kind == 'arm':
            self._refresh_publishers()
            ok, text = self.logic.arm()
        elif kind == 'disarm':
            ok, text = self.logic.disarm('operator')
            self.pub_cancel.publish(Empty())
        elif kind == 'stop':
            out = self.logic.stop()
            self.pub_cancel.publish(Empty())
            self.pub_cmd.publish(Twist())
            ok, text = True, out.reason
        elif kind == 'goal_done':
            self.logic.note_goal_done()
            ok, text = True, 'ok'
        else:
            ok, text = False, 'jenis tidak dikenal'
        if kind == 'heartbeat' and ok:
            return                          # detak yang sukses tidak boleh menimpa balasan perintah ARM/DISARM/STOP
        self._reply = ('OK ' if ok else 'DITOLAK ') + kind + ': ' + text
        if kind != 'heartbeat':
            self.get_logger().info(self._reply)

    def _refresh_publishers(self):
        names = {i.node_name for i in self.get_publishers_info_by_topic(self.motor_topic)}
        extras = [n for n in names if n not in self.allowed]
        self.logic.note_cmd_vel_publishers(self.required + len(extras))
        return extras

    # --- siklus
    def _tick(self):
        self._ticks += 1
        if self._ticks % 10 == 0:
            self._refresh_publishers()
        out = self.logic.step()
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = (out.linear, out.angular) if out.state == ACTIVE else (0.0, 0.0)
        self.pub_cmd.publish(cmd)
        if out.cancel_goal:
            self.pub_cancel.publish(Empty())
            self.get_logger().warn(f'goal dibatalkan: {out.reason}')
        if self._ticks % 4 == 0:
            snap = self.logic.snapshot()
            snap.update(out_linear=round(out.linear, 3), out_angular=round(out.angular, 3), speed_scale=out.speed_scale, reply=self._reply)
            self.pub_state.publish(String(data=json.dumps(snap)))


def main(args=None):
    rclpy.init(args=args)
    node = NavCmdGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
