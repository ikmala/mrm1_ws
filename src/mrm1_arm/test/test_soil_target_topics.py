"""Edge-role defaults must subscribe to local topics, never the laptop remote bridge names."""
import rclpy
import pytest
from mrm1_arm.soil_target import SoilTarget


@pytest.fixture
def ros():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


def _topics(node):
    return (node.get_parameter('joint_states_topic').value,
            node.get_parameter('soil_topic').value)


def test_laptop_defaults_keep_remote_bridge_topics(ros, monkeypatch):
    monkeypatch.delenv('MRM1_DEPLOYMENT_ROLE', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    node = SoilTarget()
    try:
        assert _topics(node) == ('/remote_joint_states', '/remote/sensors/soil')
    finally:
        node.destroy_node()


def test_edge_role_env_selects_local_topics(ros, monkeypatch):
    monkeypatch.setenv('MRM1_DEPLOYMENT_ROLE', 'edge')
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    node = SoilTarget()
    try:
        assert _topics(node) == ('/joint_states', '/sensors/soil')
    finally:
        node.destroy_node()


def test_domain_zero_alone_selects_local_topics(ros, monkeypatch):
    monkeypatch.delenv('MRM1_DEPLOYMENT_ROLE', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    node = SoilTarget()
    try:
        assert _topics(node) == ('/joint_states', '/sensors/soil')
    finally:
        node.destroy_node()
