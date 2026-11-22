"""Edge-role defaults must read joint feedback from /joint_states_stamped (published
always-on by joint_state_stamper alongside mrm1-arm-driver.service, mode=real --
see arm.launch.py, condition=is_real, independent of with_rsp) and local /odom,
never the laptop-only /remote_joint_states / /remote/odom TCP-bridge names."""
import rclpy
import pytest
from mrm1_arm.arm_ik_node import ArmIkNode


@pytest.fixture
def ros():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


def _topics(node):
    return (node.get_parameter('joint_states_topic').value,
            node.get_parameter('odom_topic').value)


def test_laptop_defaults_keep_sim_and_remote_odom_topics(ros, monkeypatch):
    monkeypatch.delenv('MRM1_DEPLOYMENT_ROLE', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    node = ArmIkNode()
    try:
        assert _topics(node) == ('/joint_states', '/remote/odom')
    finally:
        node.destroy_node()


def test_edge_role_env_selects_local_stamped_and_odom_topics(ros, monkeypatch):
    monkeypatch.setenv('MRM1_DEPLOYMENT_ROLE', 'edge')
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    node = ArmIkNode()
    try:
        assert _topics(node) == ('/joint_states_stamped', '/odom')
    finally:
        node.destroy_node()


def test_domain_zero_alone_selects_local_stamped_and_odom_topics(ros, monkeypatch):
    monkeypatch.delenv('MRM1_DEPLOYMENT_ROLE', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    node = ArmIkNode()
    try:
        assert _topics(node) == ('/joint_states_stamped', '/odom')
    finally:
        node.destroy_node()
