"""ROS graph regressions; run with unittest in the sourced ROS workspace."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.context import Context
import yaml


NODE_NAME = "interceptor_node"
DEFAULT_TOPICS = {
    "imu": "/mavros/imu/data",
    "bbox": "/fpv/target_bbox",
    "gimbal": "/fpv/gimbal",
    "attitude_increment": "/fpv/attitude_increment",
    "extended_state": "/mavros/extended_state",
    "mission_launch": "/fpv/tracker_trigger",
    "mission": "/fpv/mission_launch",
    "control": "/fpv/control_command",
    "mission_state": "/fpv/mission_state",
}
SUBSCRIPTIONS = {
    "imu": "sensor_msgs/msg/Imu",
    "bbox": "vision_msgs/msg/Detection2D",
    "gimbal": "sensor_msgs/msg/Imu",
    # the bridge's 0x17: a rotation the simulator applied to the body without a gyro signal
    "attitude_increment": "geometry_msgs/msg/Vector3Stamped",
    "extended_state": "mavros_msgs/msg/ExtendedState",
    "mission_launch": "std_msgs/msg/Header",
    "mission": "std_msgs/msg/Bool",
}
PUBLICATIONS = {
    "control": "quadrotor_msgs/msg/ControlCommand",
    "mission_state": "std_msgs/msg/Bool",
}
# The radar relay (radar.enable): each object's world pose and velocity as an Odometry.
RADAR_TOPICS = {"radar_target": "/fpv/radar/target", "radar_own": "/fpv/radar/interceptor"}
RADAR_SUBSCRIPTIONS = {"radar_target": "nav_msgs/msg/Odometry", "radar_own": "nav_msgs/msg/Odometry"}
# The observer's diagnostics stream (leso.debug_topic; empty = off).
DEBUG_TOPICS = {"leso_debug": "/fpv/leso/debug"}
DEBUG_PUBLICATIONS = {"leso_debug": "std_msgs/msg/Float64MultiArray"}
# The MISSION gimbal command (gimbal.command_enable; apm_bridge executes it): published only while
# the switch is on - the declared default has no such endpoint
# (test_defaults_preserve_existing_endpoint_names); the packaged profile has it on since 2026-12-30.
GIMBAL_COMMAND_TOPICS = {"gimbal_command": "/fpv/gimbal_command"}
GIMBAL_COMMAND_PUBLICATIONS = {"gimbal_command": "quadrotor_msgs/msg/GimbalCommand"}
GIMBAL_COMMAND_ON = {"gimbal": {"command_enable": True}}
# The node refuses to start without valid camera intrinsics (fov_deg or K matrix); topic-wiring
# runs that don't exercise vision still need a minimal valid camera block.
MINIMAL_CAMERA = {"camera": {"fov_deg": 60.0}}


class InterceptorTopicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.domain = int(os.environ.get("ROS_DOMAIN_ID", "178"))
        cls.context = Context()
        rclpy.init(context=cls.context, domain_id=cls.domain)
        cls.probe = rclpy.create_node("interceptor_topics_probe", context=cls.context)
        # The node binary and the package's share directory come from the ament index of the
        # installed workspace; INTERCEPTOR_NODE_BIN and INTERCEPTOR_PKG_SHARE override them for a
        # check of the build tree before the install step.
        cls.binary = Path(os.environ.get("INTERCEPTOR_NODE_BIN")
                          or Path(get_package_prefix("drone_interceptor")) / "lib/drone_interceptor" / NODE_NAME)
        cls.share = Path(os.environ.get("INTERCEPTOR_PKG_SHARE") or get_package_share_directory("drone_interceptor"))

    @classmethod
    def tearDownClass(cls):
        cls.probe.destroy_node()
        rclpy.shutdown(context=cls.context)

    @contextmanager
    def running_node(self, extra=(), parameters=None):
        with tempfile.TemporaryDirectory(prefix="interceptor_topics_") as directory:
            command = [str(self.binary), "--ros-args"]
            if parameters is not None:
                path = Path(directory) / "parameters.yaml"
                path.write_text(json.dumps({"/**": {"ros__parameters": parameters}}))
                command += ["--params-file", str(path)]
            command += list(extra)
            with tempfile.TemporaryFile(mode="w+") as output:
                process = subprocess.Popen(
                    command, stdout=output, stderr=subprocess.STDOUT,
                    env={**os.environ, "ROS_DOMAIN_ID": str(self.domain)})
                try:
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        output.seek(0)
                        text = output.read()
                        if process.poll() is not None:
                            self.fail(f"controller exited {process.returncode}:\n{text}")
                        if "Interceptor node ready" in text:
                            break
                        time.sleep(.05)
                    else:
                        self.fail(f"controller did not become ready:\n{text}")
                    yield
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait(timeout=5)
                            self.fail("controller did not stop after SIGINT")

    def assert_topics(self, expected, namespace="/", subscriptions=SUBSCRIPTIONS, publications=PUBLICATIONS):
        """Waits until the node shows every endpoint of `subscriptions` / `publications` (key ->
        message type, the name being expected[key]), then checks that the node's graph is exactly
        that set."""
        deadline = time.monotonic() + 5
        found_subscriptions, found_publications = {}, {}
        while time.monotonic() < deadline:
            if (NODE_NAME, namespace) not in self.probe.get_node_names_and_namespaces():
                time.sleep(.05)
                continue
            found_subscriptions = dict(self.probe.get_subscriber_names_and_types_by_node(NODE_NAME, namespace))
            found_publications = dict(self.probe.get_publisher_names_and_types_by_node(NODE_NAME, namespace))
            if all(found_subscriptions.get(expected[key]) == [value]
                   for key, value in subscriptions.items()) and all(
                       found_publications.get(expected[key]) == [value]
                       for key, value in publications.items()):
                self.assertEqual(set(found_subscriptions) - {"/parameter_events"},
                                 {expected[key] for key in subscriptions})
                self.assertEqual(set(found_publications) - {"/parameter_events", "/rosout"},
                                 {expected[key] for key in publications})
                return
            time.sleep(.05)
        self.fail(f"expected {expected}; subscriptions={found_subscriptions}; publications={found_publications}")

    def test_defaults_preserve_existing_endpoint_names(self):
        with self.running_node(parameters=MINIMAL_CAMERA):
            self.assert_topics(DEFAULT_TOPICS)

    def test_packaged_yaml_controls_endpoint_names(self):
        config = self.share / "config" / "interceptor_params.yaml"
        parameters = yaml.safe_load(config.read_text())["interceptor_node"]["ros__parameters"]
        publications = PUBLICATIONS
        if parameters.get("gimbal", {}).get("command_enable"):
            # the profile ships with the MISSION gimbal command on (since 2026-12-30): its topic is
            # one of the profile's topics and its publisher is in the node's graph
            self.assertIn("gimbal_command", parameters["topics"])
            publications = {**PUBLICATIONS, **GIMBAL_COMMAND_PUBLICATIONS}
        with self.running_node(parameters=parameters):
            self.assert_topics(parameters["topics"], publications=publications)

    def test_gimbal_command_switched_off_on_the_packaged_profile(self):
        """gimbal.command_enable:=false on the packaged profile, which ships with it on: the
        command's publisher is gone and nothing else changes (the graph of the profile before
        2026-12-30)."""
        config = self.share / "config" / "interceptor_params.yaml"
        parameters = yaml.safe_load(config.read_text())["interceptor_node"]["ros__parameters"]
        if not parameters.get("gimbal", {}).get("command_enable"):
            self.skipTest("the packaged profile does not ship with the command on")
        parameters["gimbal"] = {**parameters["gimbal"], "command_enable": False}
        topics = {key: value for key, value in parameters["topics"].items() if key != "gimbal_command"}
        with self.running_node(parameters=parameters):
            self.assert_topics(topics)

    def test_custom_topic_parameters_bind_all_endpoints(self):
        topics = {key: f"/configured/{key}" for key in DEFAULT_TOPICS}
        with self.running_node(parameters={"topics": topics, **MINIMAL_CAMERA}):
            self.assert_topics(topics)

    def test_relative_names_and_gimbal_remapping_follow_ros_rules(self):
        topics = {key: f"configured/{key}" for key in DEFAULT_TOPICS}
        expected = {key: f"/topic_test/{value}" for key, value in topics.items()}
        expected["gimbal"] = "/remapped/gimbal"
        with self.running_node(
                extra=("-r", "__ns:=/topic_test", "-r", "configured/gimbal:=/remapped/gimbal"),
                parameters={"topics": topics, **MINIMAL_CAMERA}):
            self.assert_topics(expected, "/topic_test")

    def test_radar_enable_adds_the_relay_subscriptions_alone(self):
        """radar.enable: the relay's two feeds, and nothing else new."""
        with self.running_node(parameters={"radar": {"enable": True}, **MINIMAL_CAMERA}):
            self.assert_topics({**DEFAULT_TOPICS, **RADAR_TOPICS},
                               subscriptions={**SUBSCRIPTIONS, **RADAR_SUBSCRIPTIONS})

    def test_leso_debug_topic_adds_the_debug_publication_alone(self):
        """leso.debug_topic: the observer's diagnostics array, and nothing else new."""
        with self.running_node(parameters={"leso": {"debug_topic": DEBUG_TOPICS["leso_debug"]}, **MINIMAL_CAMERA}):
            self.assert_topics({**DEFAULT_TOPICS, **DEBUG_TOPICS},
                               publications={**PUBLICATIONS, **DEBUG_PUBLICATIONS})

    def test_gimbal_command_enable_adds_the_command_publication_alone(self):
        """gimbal.command_enable: the command's publisher, and nothing else new."""
        with self.running_node(parameters={**GIMBAL_COMMAND_ON, **MINIMAL_CAMERA}):
            self.assert_topics({**DEFAULT_TOPICS, **GIMBAL_COMMAND_TOPICS},
                               publications={**PUBLICATIONS, **GIMBAL_COMMAND_PUBLICATIONS})

    def test_gimbal_command_topic_follows_ros_rules(self):
        """topics.gimbal_command: an absolute name as given; a relative one under the namespace,
        and a remap of it wins - like every other endpoint of the node."""
        publications = {**PUBLICATIONS, **GIMBAL_COMMAND_PUBLICATIONS}
        with self.running_node(parameters={**GIMBAL_COMMAND_ON,
                                           "topics": {"gimbal_command": "/configured/gimbal_command"},
                                           **MINIMAL_CAMERA}):
            self.assert_topics({**DEFAULT_TOPICS, "gimbal_command": "/configured/gimbal_command"},
                               publications=publications)
        topics = {key: f"configured/{key}" for key in DEFAULT_TOPICS}
        topics["gimbal_command"] = "configured/gimbal_command"
        expected = {key: f"/topic_test/{value}" for key, value in topics.items()}
        expected["gimbal"] = "/remapped/gimbal"
        expected["gimbal_command"] = "/remapped/gimbal_command"
        with self.running_node(
                extra=("-r", "__ns:=/topic_test", "-r", "configured/gimbal:=/remapped/gimbal",
                       "-r", "configured/gimbal_command:=/remapped/gimbal_command"),
                parameters={**GIMBAL_COMMAND_ON, "topics": topics, **MINIMAL_CAMERA}):
            self.assert_topics(expected, "/topic_test", publications=publications)


if __name__ == "__main__":
    unittest.main()
