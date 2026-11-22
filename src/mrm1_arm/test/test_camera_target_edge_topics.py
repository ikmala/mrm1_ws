"""Edge-role defaults must subscribe to the Jetson-local V4L2 publisher topics
directly, never the laptop-only /semantic_transport/* Zenoh-receiver indirection
(see camera_target.py docstring, item: porting to Jetson native)."""
import rclpy
import pytest
from mrm1_arm.camera_target import CameraTarget


@pytest.fixture
def ros():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


def _topics(node):
    return (node.get_parameter('rgb_topic').value,
            node.get_parameter('depth_topic').value,
            node.get_parameter('camera_info_topic').value)


def test_laptop_defaults_keep_semantic_transport_topics(ros, monkeypatch):
    monkeypatch.delenv('MRM1_DEPLOYMENT_ROLE', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    node = CameraTarget()
    try:
        assert _topics(node) == ('/semantic_transport/rgb', '/semantic_transport/depth',
                                 '/semantic_transport/camera_info')
    finally:
        node.destroy_node()


def test_edge_role_env_selects_local_v4l2_topics(ros, monkeypatch):
    monkeypatch.setenv('MRM1_DEPLOYMENT_ROLE', 'edge')
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    node = CameraTarget()
    try:
        assert _topics(node) == ('/zed/zed_node/rgb/image_rect_color',
                                 '/zed/zed_node/depth/depth_registered',
                                 '/zed/zed_node/rgb/camera_info')
    finally:
        node.destroy_node()


def test_domain_zero_alone_selects_local_v4l2_topics(ros, monkeypatch):
    monkeypatch.delenv('MRM1_DEPLOYMENT_ROLE', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    node = CameraTarget()
    try:
        assert _topics(node) == ('/zed/zed_node/rgb/image_rect_color',
                                 '/zed/zed_node/depth/depth_registered',
                                 '/zed/zed_node/rgb/camera_info')
    finally:
        node.destroy_node()
