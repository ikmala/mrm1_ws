"""Publish a saved MRM1 RGB PLY map as a ROS PointCloud2 topic.

This is deliberately independent from the live RGB-D/SAM pipeline: opening an
old map in RViz must not require a camera connection, TCP receiver, or robot.
"""

from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField


class PlyPointCloudPublisher(Node):
    def __init__(self):
        super().__init__('ply_pointcloud_publisher')
        self.declare_parameter('ply_path', '')
        self.declare_parameter('topic', '/semantic_map/saved_pointcloud')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_period_sec', 1.0)
        # Opsional: peta 2D (map_server .yaml) diterbitkan bersama sebagai lantai di RViz.
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('map_topic', '/semantic_map/grid')

        ply_path = Path(self.get_parameter('ply_path').value).expanduser()
        if not ply_path.is_file():
            raise FileNotFoundError(
                f'Berkas PLY tidak ditemukan: {ply_path}. '
                'Isi parameter ply_path dengan berkas *_semantic3d.ply.')

        if b'binary_little_endian' in ply_path.read_bytes()[:200]:
            points, colours = self._read_binary_rgb_ply(ply_path)
        else:
            points, colours = self._read_ascii_rgb_ply(ply_path)
        self._message = self._make_message(points, colours)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._publisher = self.create_publisher(
            PointCloud2, self.get_parameter('topic').value, qos)
        self._grid = None
        map_yaml = str(self.get_parameter('map_yaml').value)
        if map_yaml:
            self._grid = self._make_grid(Path(map_yaml).expanduser())
            self._grid_publisher = self.create_publisher(
                OccupancyGrid, self.get_parameter('map_topic').value, qos)
        period = max(0.1, float(self.get_parameter('publish_period_sec').value))
        self._timer = self.create_timer(period, self._publish)
        self._publish()
        self.get_logger().info(
            f'Memuat {len(points)} titik dari {ply_path.name}; '
            f'terbit di {self.get_parameter("topic").value} '
            f'(frame {self.get_parameter("frame_id").value}).')

    def _publish(self):
        self._message.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(self._message)
        if self._grid is not None:
            self._grid.header.stamp = self._message.header.stamp
            self._grid_publisher.publish(self._grid)

    def _make_grid(self, yaml_path):
        """map_server .yaml + .pgm -> OccupancyGrid (trinary: 100 terisi, 0 bebas, -1 tidak diketahui)."""
        import cv2
        import yaml
        meta = yaml.safe_load(yaml_path.read_text())
        image = cv2.imread(str(yaml_path.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
        occ = image / 255.0 if meta.get('negate', 0) else (255 - image.astype(np.float64)) / 255.0
        cells = np.full(image.shape, -1, dtype=np.int8)
        cells[occ > meta.get('occupied_thresh', 0.65)] = 100
        cells[occ < meta.get('free_thresh', 0.25)] = 0
        grid = OccupancyGrid()
        grid.header.frame_id = self.get_parameter('frame_id').value
        grid.info.resolution = float(meta['resolution'])
        grid.info.width, grid.info.height = image.shape[1], image.shape[0]
        grid.info.origin.position.x, grid.info.origin.position.y = map(float, meta['origin'][:2])
        grid.info.origin.orientation.w = 1.0
        # Baris gambar paling atas = y terbesar; OccupancyGrid mulai dari y terkecil.
        grid.data = np.flipud(cells).ravel().tolist()
        return grid

    def _make_message(self, points, colours):
        packed = np.empty(
            len(points),
            dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgba', '<u4')])
        packed['x'], packed['y'], packed['z'] = points[:, 0], points[:, 1], points[:, 2]
        packed['rgba'] = (
            (255 << 24) |
            (colours[:, 0].astype(np.uint32) << 16) |
            (colours[:, 1].astype(np.uint32) << 8) |
            colours[:, 2].astype(np.uint32))
        message = PointCloud2()
        message.header.frame_id = self.get_parameter('frame_id').value
        message.height, message.width, message.is_dense = 1, len(points), True
        message.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgba', offset=12, datatype=PointField.UINT32, count=1),
        ]
        message.point_step, message.row_step = 16, 16 * len(points)
        message.data = packed.tobytes()
        return message

    @staticmethod
    def _read_binary_rgb_ply(path):
        """Read the binary float x y z + uchar red green blue PLY written by semantic_plant_map."""
        data = path.read_bytes()
        end = data.index(b'end_header\n') + len(b'end_header\n')
        header = data[:end].decode('ascii').splitlines()
        count = int(next(line.split()[-1] for line in header if line.startswith('element vertex ')))
        vertex = np.frombuffer(data[end:], count=count, dtype=[
            ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
        points = np.column_stack((vertex['x'], vertex['y'], vertex['z'])).astype(np.float32)
        colours = np.column_stack((vertex['red'], vertex['green'], vertex['blue'])).astype(np.uint8)
        return points, colours

    @staticmethod
    def _read_ascii_rgb_ply(path):
        """Read the simple ASCII x y z red green blue PLY written by semantic_graph."""
        with path.open('r', encoding='ascii') as stream:
            vertex_count = None
            properties = []
            for raw in stream:
                line = raw.strip()
                if line.startswith('element vertex '):
                    vertex_count = int(line.split()[-1])
                elif line.startswith('property '):
                    properties.append(line.split()[-1])
                elif line == 'end_header':
                    break
            else:
                raise ValueError('Header PLY tidak memiliki end_header.')

            required = ('x', 'y', 'z', 'red', 'green', 'blue')
            if vertex_count is None or not all(name in properties for name in required):
                raise ValueError('PLY harus memiliki vertex x y z red green blue.')
            data = np.loadtxt(stream, dtype=np.float32, max_rows=vertex_count)

        if vertex_count == 1:
            data = data.reshape(1, -1)
        if data.ndim != 2 or len(data) != vertex_count:
            raise ValueError(f'Jumlah vertex PLY tidak valid: {len(data)} dari {vertex_count}.')
        indices = {name: properties.index(name) for name in required}
        points = np.column_stack([data[:, indices[key]] for key in ('x', 'y', 'z')]).astype(np.float32)
        colours = np.column_stack([data[:, indices[key]] for key in ('red', 'green', 'blue')])
        return points, np.clip(colours, 0, 255).astype(np.uint8)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PlyPointCloudPublisher()
        rclpy.spin(node)
    except Exception as exc:  # ROS console should give a concise, actionable error.
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f'PLY pointcloud publisher gagal: {exc}', flush=True)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
