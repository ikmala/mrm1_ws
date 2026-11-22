#!/usr/bin/env python3
"""YOLOv8 bounding-box daun melon pada RGB 2K laptop (/semantic_transport/rgb_full).

Model dilatih dari pseudo-label warna (lihat ~/grasp_ws/datasets/melon_leaf).
Inferensi pada imgsz kecil (default 320) supaya ringan di GPU laptop; kotak
diskalakan balik dan digambar pada gambar resolusi penuh.

Terbit: /melon_leaf/overlay (Image), /melon_leaf/detections (Detection2DArray),
/melon_leaf/count (Int32).
"""
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

DEFAULT_MODEL = str(Path.home() / 'grasp_ws/runs/melon_leaf/det_v1/weights/best.pt')
CLASS_NAME = 'melon_leaf'


class MelonLeafDetector(Node):
    def __init__(self):
        super().__init__('melon_leaf_detector')
        self.declare_parameter('model', DEFAULT_MODEL)
        self.declare_parameter('rgb_topic', '/semantic_transport/rgb_full')
        self.declare_parameter('confidence', 0.35)
        self.declare_parameter('imgsz', 320)
        self.declare_parameter('device', 0)

        from ultralytics import YOLO
        self.model = YOLO(self.get_parameter('model').value)
        self.bridge = CvBridge()
        self.overlay_pub = self.create_publisher(Image, '/melon_leaf/overlay', 5)
        self.det_pub = self.create_publisher(Detection2DArray, '/melon_leaf/detections', 5)
        self.count_pub = self.create_publisher(Int32, '/melon_leaf/count', 5)
        self.create_subscription(Image, self.get_parameter('rgb_topic').value, self._image,
                                 qos_profile_sensor_data)
        self.get_logger().info(f'YOLOv8 bbox daun melon siap: {self.get_parameter("model").value}')

    def _image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        res = self.model.predict(
            bgr, imgsz=int(self.get_parameter('imgsz').value),
            conf=float(self.get_parameter('confidence').value),
            device=self.get_parameter('device').value, verbose=False)[0]
        boxes = res.boxes.xyxy.cpu().numpy()
        confs = res.boxes.conf.cpu().numpy()

        dets = Detection2DArray(header=msg.header)
        vis = bgr.copy()
        thickness = max(1, bgr.shape[1] // 640)
        for (x0, y0, x1, y1), conf in zip(boxes, confs):
            det = Detection2D(header=msg.header)
            det.bbox.center.position.x = float((x0 + x1) / 2)
            det.bbox.center.position.y = float((y0 + y1) / 2)
            det.bbox.size_x, det.bbox.size_y = float(x1 - x0), float(y1 - y0)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = CLASS_NAME, float(conf)
            det.results.append(hyp)
            dets.detections.append(det)
            cv2.rectangle(vis, (int(x0), int(y0)), (int(x1), int(y1)), (0, 255, 255), thickness)
            cv2.putText(vis, f'{conf:.2f}', (int(x0), max(0, int(y0) - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4 * thickness, (0, 255, 255), thickness)
        n = len(boxes)
        cv2.putText(vis, f'{CLASS_NAME}: {n}', (8, 24 * thickness), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7 * thickness, (255, 255, 255), thickness + 1)
        out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
        out.header = msg.header
        self.overlay_pub.publish(out)
        self.det_pub.publish(dets)
        self.count_pub.publish(Int32(data=n))
        self.get_logger().info(f'{n} daun terdeteksi', throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = MelonLeafDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
