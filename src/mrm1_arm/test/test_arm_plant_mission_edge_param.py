"""Item 7 of twinkly-dazzling-aurora.md: a Jetson-native worker must call its own
co-located gateway for servo actions by default, never the old hardcoded laptop
assumption that the Jetson edge gateway sits at a fixed LAN IP. The old default
(http://192.168.198.199:9091) only made sense when this worker always ran on the
laptop and had to reach across the network to the robot; once the worker itself
runs on the Jetson, that address is wrong (or at best a coincidence) and should
never be silently assumed again. MRM1_EDGE_GATEWAY_URL still lets a deployment
override it explicitly (e.g. a laptop-run worker pointed at a real Jetson)."""
import rclpy
import pytest
from mrm1_arm.arm_plant_mission import ArmPlantMission


@pytest.fixture
def ros():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


def test_edge_default_is_local_gateway_not_old_hardcoded_lan_ip(ros, monkeypatch):
    monkeypatch.delenv('MRM1_EDGE_GATEWAY_URL', raising=False)
    node = ArmPlantMission()
    try:
        assert node.get_parameter('edge').value == 'http://127.0.0.1:9091'
        assert node.get_parameter('gateway').value == 'http://127.0.0.1:9091'
    finally:
        node.destroy_node()


def test_edge_env_override_still_available_for_non_colocated_deployments(ros, monkeypatch):
    monkeypatch.setenv('MRM1_EDGE_GATEWAY_URL', 'http://10.0.0.5:9091')
    node = ArmPlantMission()
    try:
        assert node.get_parameter('edge').value == 'http://10.0.0.5:9091'
    finally:
        node.destroy_node()
