"""Regression: a service failure after INFO must be reported, not crash rclpy."""
from types import SimpleNamespace
import rclpy
from mrm1_arm.arm_plant_mission import ArmPlantMission
from mrm1_arm.soil_target import SoilTarget


def test_alternating_success_and_failure_can_be_logged():
    rclpy.init()
    node = rclpy.create_node('soil_logging_regression')
    published = []
    proxy = SimpleNamespace(get_logger=node.get_logger,
                            pub_status=SimpleNamespace(publish=published.append))
    try:
        for failed in (False, True, False, True):
            ArmPlantMission.log(proxy, 'mission result', error=failed)
            SoilTarget._status(proxy, ok=not failed, pesan='scan result')
        assert len(published) == 4
    finally:
        node.destroy_node()
        rclpy.shutdown()
