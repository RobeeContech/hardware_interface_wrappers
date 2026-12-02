"""Check installed plugins and interface claims; C++ tests cover transmission mathematics."""

from datetime import datetime, timezone
import os
from pathlib import Path
import shutil
import time
import unittest

from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import pytest
import rclpy


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output" / "tests" / (
    "controller_activation_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ"))
if OUTPUT.exists():
    shutil.rmtree(OUTPUT)
OUTPUT.mkdir(parents=True)
os.environ["ROS_LOG_DIR"] = str(OUTPUT)


@pytest.mark.launch_test
def generate_test_description():
    launch_file = ROOT / "launch" / "transmission_wrapper_robot2.test.launch.py"
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file))),
        launch_testing.actions.ReadyToTest()])


class TestControllerActivation(unittest.TestCase):
    def test_installed_plugins_claim_all_joint_interfaces(self):
        rclpy.init()
        node = rclpy.create_node("test_controller_activation")
        try:
            client = node.create_client(ListControllers,
                                        "/controller_manager/list_controllers")
            self.assertTrue(client.wait_for_service(timeout_sec=10.0))
            deadline = time.monotonic() + 10.0
            controllers = {}
            while time.monotonic() < deadline:
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(node,
                                                future,
                                                timeout_sec=1.0)
                if future.done() and future.result() is not None:
                    controllers = {entry.name: entry for entry in future.result().controller}
                    if all(name in controllers and controllers[name].state == "active"
                           for name in ("joint_controller", "joint_state_broadcaster")):
                        break
                rclpy.spin_once(node,
                               timeout_sec=0.1)
            with (OUTPUT / "assertions.log").open("w") as log:
                log.write(str(controllers) + "\n")
            for name in ("joint_controller", "joint_state_broadcaster"):
                self.assertIn(name,
                              controllers)
                self.assertEqual(controllers[name].state,
                                 "active")
            self.assertEqual(set(controllers["joint_controller"].claimed_interfaces),
                             {f"joint{joint}/{interface}"
                              for joint in (1, 2, 3) for interface in ("position", "velocity")})
        finally:
            node.destroy_node()
            rclpy.shutdown()
