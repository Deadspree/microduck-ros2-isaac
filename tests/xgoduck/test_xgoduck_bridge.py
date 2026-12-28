"""Exercise the physical runtime adapter without ROS or robot access."""
import json
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros2_ws/src/xgoduck/xgoduck_bridge"))
from xgoduck_bridge.client import (  # noqa: E402
    NoRedirect, RuntimeClient, VelocityGate, ZERO, motion_problem,
)


def ready_status():
    return dict(
        mode="policy", input_source="web", enabled=True, control_ready=True,
        full_robot_ready=True, imu_ok=True, fault_hold=False, bridge_recovery=False,
        mcu_watchdog=False, feedback_age_ms=10.0, mcu_command_age_us=10000,
        active_model="xgoduck_walk.onnx", roller={"enabled": False}, battery={"low": False},
    )


class GateTests(unittest.TestCase):
    def test_neutral_can_be_followed_by_idle_time_before_new_travel(self):
        gate = VelocityGate()
        gate.receive(ZERO, 1.)
        self.assertEqual(gate.select(10., True), ZERO)
        gate.receive((.03, 0., 0.), 11.)
        self.assertEqual(gate.select(11., True), (.03, 0., 0.))

    def test_startup_requires_neutral_and_timeout_cannot_resume_old_travel(self):
        gate = VelocityGate()
        gate.receive((.04, 0., .1), 1.)
        self.assertEqual(gate.select(1., True), ZERO)
        gate.receive(ZERO, 1.1)
        gate.receive((.04, 0., .1), 1.2)
        self.assertEqual(gate.select(1.3, True), (.04, 0., .1))
        self.assertEqual(gate.select(1.6, True), ZERO)
        gate.receive((.04, 0., .1), 1.7)
        self.assertEqual(gate.select(1.7, True), ZERO)
        gate.receive(ZERO, 1.8)
        gate.receive((.04, 0., .1), 1.9)
        self.assertEqual(gate.select(1.9, True), (.04, 0., .1))

    def test_fault_and_bad_commands_invalidate_travel(self):
        for invalid in ((float("nan"), 0, 0), (float("inf"), 0, 0), (.06, 0, 0),
                        (0, .01, 0), (0, 0, .21), (True, 0, 0)):
            gate = VelocityGate()
            gate.receive(ZERO, 1.)
            gate.receive((.04, 0., 0.), 1.1)
            with self.assertRaises(ValueError):
                gate.receive(invalid, 1.2)
            self.assertEqual(gate.select(1.2, True), ZERO)
            self.assertTrue(gate.needs_neutral)
        gate.receive(ZERO, 2.)
        gate.receive((.04, 0., 0.), 2.1)
        self.assertEqual(gate.select(2.1, False), ZERO)
        self.assertTrue(gate.needs_neutral)

    def test_health_checks_block_missing_stale_or_wrong_owner(self):
        self.assertEqual(motion_problem(ready_status()), "")
        for key in ready_status():
            status = ready_status()
            del status[key]
            self.assertTrue(motion_problem(status), key)
        for patch in ({"feedback_age_ms": 150}, {"mcu_command_age_us": -1},
                      {"input_source": "gamepad"}, {"enabled": 1},
                      {"active_model": "xgoduck_getup.onnx"}, {"mode": "hold"},
                      {"battery": {"low": True}}, {"roller": {"enabled": True}}):
            self.assertTrue(motion_problem(ready_status() | patch), patch)


class HttpTests(unittest.TestCase):
    def client(self, payload, allow_motion=False):
        client = RuntimeClient("http://robot.local:9527", allow_motion=allow_motion)
        response = Mock()
        response.__enter__ = Mock(return_value=response)
        response.__exit__ = Mock(return_value=False)
        response.read.return_value = json.dumps(payload).encode()
        response.geturl.return_value = client.url + ("/api/command" if allow_motion else "/api/status")
        client.opener = Mock()
        client.opener.open.return_value = response
        return client

    def test_default_is_get_only_even_when_motion_requested(self):
        client = self.client(ready_status())
        self.assertEqual(client.status()["mode"], "policy")
        req = client.opener.open.call_args.args[0]
        self.assertEqual(req.get_method(), "GET")
        self.assertIsNone(req.data)
        with self.assertRaises(ValueError):
            client.command((.01, 0., 0.))
        self.assertEqual(client.opener.open.call_count, 1)

    def test_motion_sends_only_bounded_twist_and_checks_ignored_result(self):
        client = self.client({"ok": True}, allow_motion=True)
        client.command((.03, 0., -.1))
        req = client.opener.open.call_args.args[0]
        self.assertEqual(req.get_method(), "POST")
        self.assertEqual(json.loads(req.data), {"twist": [.03, 0., -.1]})
        client = self.client({"ok": True, "ignored": "inactive input source"}, allow_motion=True)
        with self.assertRaisesRegex(ValueError, "did not accept"):
            client.command(ZERO)

    def test_unrecognized_response_and_redirects_are_rejected(self):
        with self.assertRaises(ValueError):
            self.client({"message": "some other service"}).status()
        with self.assertRaises(ValueError):
            NoRedirect().redirect_request(None, None, 302, "Found", {}, "http://other/")

    def test_url_validation_and_network_failure(self):
        for url in ("", "file:///etc/passwd", "http://user:pass@robot/", "http://robot/api/status"):
            with self.assertRaises(ValueError):
                RuntimeClient(url)
        client = self.client(ready_status())
        client.opener.open.side_effect = TimeoutError("timed out")
        with self.assertRaises(TimeoutError):
            client.status()

    def test_long_read_only_timeout_cannot_be_used_for_motion(self):
        self.assertEqual(RuntimeClient("http://robot:9527", timeout=1.).timeout, 1.)
        with self.assertRaises(ValueError):
            RuntimeClient("http://robot:9527", timeout=1., allow_motion=True)
        for timeout in (0., -1., float("nan"), 2.01):
            with self.assertRaises(ValueError):
                RuntimeClient("http://robot:9527", timeout=timeout)

    def test_tof_endpoint_is_a_separate_get_only_request(self):
        client = self.client({'state':'ranging'})
        response = client.opener.open.return_value.__enter__.return_value
        response.geturl.return_value = client.url + '/api/tof/status'
        self.assertEqual(client.tof_status()['state'], 'ranging')
        request = client.opener.open.call_args.args[0]
        self.assertEqual(request.get_method(), 'GET')
        self.assertIsNone(request.data)


class NodeCycleTests(unittest.TestCase):
    """Check timer decisions with stub ROS interfaces, not a live ROS executor."""

    def make_node(self, allow_motion=True):
        stubs = {
            "geometry_msgs": Mock(), "geometry_msgs.msg": SimpleNamespace(Twist=object),
            "rclpy": Mock(), "rclpy.node": SimpleNamespace(Node=object),
            "rclpy.clock": SimpleNamespace(Clock=Mock(), ClockType=Mock()),
            "rclpy.executors": SimpleNamespace(ExternalShutdownException=RuntimeError),
            "rcl_interfaces": Mock(), "rcl_interfaces.msg": SimpleNamespace(ParameterDescriptor=Mock()),
            "std_msgs": Mock(), "std_msgs.msg": SimpleNamespace(String=SimpleNamespace),
        }
        path = Path(__file__).resolve().parents[2] / "ros2_ws/src/xgoduck/xgoduck_bridge/xgoduck_bridge/node.py"
        spec = importlib.util.spec_from_file_location("xgoduck_bridge.test_node", path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, stubs):
            spec.loader.exec_module(module)
        node = module.XgoDuckBridge.__new__(module.XgoDuckBridge)
        node.client = Mock(allow_motion=allow_motion)
        node.client.status.return_value = ready_status()
        node.gate = VelocityGate()
        node.forwarded, node.last_problem = False, None
        node.status_pub, node.bridge_pub = Mock(), Mock()
        node.get_logger = Mock(return_value=Mock())
        return node, module

    def test_read_only_cycle_never_posts(self):
        node, module = self.make_node(allow_motion=False)
        node.tick()
        node.client.command.assert_not_called()
        diagnostic = json.loads(node.bridge_pub.publish.call_args.args[0].data)
        self.assertTrue(diagnostic["connected"])
        self.assertFalse(diagnostic["motion_enabled"])

    def test_command_is_expired_after_slow_status_poll(self):
        node, module = self.make_node()
        node.gate.receive(ZERO, 1.)
        node.gate.receive((.03, 0., 0.), 1.1)
        with patch.object(module.time, "monotonic", return_value=2.):
            node.tick()
        node.client.command.assert_called_once_with(ZERO)
        self.assertTrue(node.gate.needs_neutral)

    def test_runtime_fault_cancels_previous_travel(self):
        node, module = self.make_node()
        node.forwarded = True
        node.gate.receive(ZERO, 1.)
        node.gate.receive((.03, 0., 0.), 1.1)
        node.client.status.return_value = ready_status() | {"imu_ok": False}
        node.tick()
        node.client.command.assert_called_once_with(ZERO)
        self.assertTrue(node.gate.needs_neutral)
        self.assertFalse(node.forwarded)

    def test_disconnect_and_ignored_commands_latch_neutral(self):
        for error_in in ("status", "command"):
            node, module = self.make_node()
            node.gate.receive(ZERO, 1.)
            node.gate.receive((.03, 0., 0.), 1.1)
            getattr(node.client, error_in).side_effect = OSError("disconnected")
            with patch.object(module.time, "monotonic", return_value=1.2):
                node.tick()
            self.assertTrue(node.gate.needs_neutral)
            diagnostic = json.loads(node.bridge_pub.publish.call_args.args[0].data)
            self.assertFalse(diagnostic["runtime_motion_ready"])
            self.assertEqual(diagnostic["connected"], error_in != "status")


if __name__ == "__main__":
    unittest.main()
