"""ROS 2 subscription and connection contracts without a ROS installation."""

from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from swarm.web_bridge.ros2_mocap import Ros2MocapSource
from swarm.web_bridge.runtime import DeviceRuntime


class Ros2MocapTest(unittest.TestCase):
    def setUp(self):
        self.context = Mock()
        self.context.ok.return_value = True
        self.node = Mock()
        self.executor = Mock()
        idle = Event()
        self.executor.spin_once.side_effect = lambda timeout_sec: idle.wait(timeout_sec)
        self.rclpy = SimpleNamespace(init=Mock(), create_node=Mock(return_value=self.node))
        self.modules = {
            "rclpy": self.rclpy,
            "geometry_msgs.msg": SimpleNamespace(PoseStamped=object(), TwistStamped=object()),
            "rclpy.context": SimpleNamespace(Context=Mock(return_value=self.context)),
            "rclpy.executors": SimpleNamespace(
                ExternalShutdownException=type("ExternalShutdownException", (Exception,), {}),
                SingleThreadedExecutor=Mock(return_value=self.executor),
            ),
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
            "rclpy.signals": SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=object())),
        }

    def test_web_connection_subscribes_and_publishes_ros2_state(self):
        runtime = DeviceRuntime(ros_version=2, monitor_only=True)
        self.addCleanup(runtime.close)
        with patch.dict("sys.modules", self.modules), patch(
            "swarm.web_bridge.runtime.connect_ros", side_effect=AssertionError("ROS 1 probe")
        ):
            state = runtime.request("connect")
        self.assertTrue(state["connected"])
        self.assertEqual(state["rosVersion"], 2)

        subscriptions = {
            call.args[1]: (call.args[0], call.args[2], call.args[3])
            for call in self.node.create_subscription.call_args_list
        }
        self.assertEqual(set(subscriptions), {
            f"/vrpn_client_node/{vehicle_id}/{kind}"
            for vehicle_id in ("car3", "car6", "car7")
            for kind in ("pose", "twist")
        })
        pose_type, receive_pose, qos = subscriptions["/vrpn_client_node/car3/pose"]
        twist_type, receive_twist, _ = subscriptions["/vrpn_client_node/car3/twist"]
        self.assertIs(pose_type, self.modules["geometry_msgs.msg"].PoseStamped)
        self.assertIs(twist_type, self.modules["geometry_msgs.msg"].TwistStamped)
        self.assertIs(qos, self.modules["rclpy.qos"].qos_profile_sensor_data)

        vector = SimpleNamespace(x=0.2, y=0.3, z=0.0)
        header = SimpleNamespace(stamp=SimpleNamespace(sec=5, nanosec=250_000_000), frame_id="world")
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=10.0) as now:
            receive_pose(SimpleNamespace(header=header, pose=SimpleNamespace(
                position=vector, orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))
            self.assertFalse(runtime.source.get_snapshot().states["car3"].valid)
            receive_twist(SimpleNamespace(header=header, twist=SimpleNamespace(
                linear=vector, angular=vector)))
            snapshot = runtime.source.get_snapshot()
            self.assertEqual(snapshot.timestamp, 5.25)
            self.assertTrue(snapshot.states["car3"].valid)
            self.assertFalse(snapshot.states["car6"].valid)
            body = runtime.request("connect")["bodies"][0]
            self.assertTrue(body["online"])
            self.assertEqual(body["x"], 0.2)
            now.return_value = 11.0
            self.assertFalse(runtime.source.get_snapshot().states["car3"].valid)

        self.assertFalse(runtime.request("disconnect")["connected"])
        self.executor.shutdown.assert_called_once()
        self.node.destroy_node.assert_called_once()
        self.context.try_shutdown.assert_called_once()

    def test_switching_transport_and_observation_settings_after_disconnect(self):
        from test_web_bridge import MemorySource

        runtime = DeviceRuntime(ros_connect=lambda: None, source_factory=MemorySource)
        self.addCleanup(runtime.close)
        first = runtime.request("connect", {
            "rosVersion": 1, "topicPrefix": "/tracked",
            "rigidBodyIds": ["car3", "car6", "car7", "reference"],
        })
        self.assertEqual(first["rosVersion"], 1)
        self.assertEqual([body["id"] for body in first["mocap"]["bodies"]],
                         ["car3", "car6", "car7", "reference"])
        self.assertNotIn("reference", [body["id"] for body in first["bodies"]])
        self.assertTrue(runtime._ready())
        with self.assertRaisesRegex(ValueError, "先断开"):
            runtime.request("connect", {"rosVersion": 2})
        runtime.request("disconnect")
        second = runtime.request("connect", {
            "rosVersion": 2, "topicPrefix": "/other", "rigidBodyIds": ["reference"],
        })
        self.assertEqual(second["rosVersion"], 2)
        self.assertEqual(second["mocap"]["topicPrefix"], "/other")
        self.assertTrue(second["mocap"]["bodies"][0]["online"])
        self.assertFalse(runtime._ready())

    def test_discovers_publishers_and_displays_pose_without_twist(self):
        from test_web_bridge import eventually

        self.node.get_topic_names_and_types.return_value = [
            ("/vrpn_client_node/car3/pose", ["geometry_msgs/msg/PoseStamped"]),
            ("/arena/reference/pose", ["geometry_msgs/msg/PoseStamped"]),
            ("/arena/unrelated/pose", ["std_msgs/msg/String"]),
        ]
        self.node.count_publishers.return_value = 1
        runtime = DeviceRuntime(monitor_only=True)
        self.addCleanup(runtime.close)
        with patch.dict("sys.modules", self.modules):
            runtime.request("connect", {"rosVersion": 2, "discover": True})
        eventually(lambda: len(runtime.status()["mocap"]["bodies"]) == 2)
        subscriptions = {call.args[1]: call.args[2]
                         for call in self.node.create_subscription.call_args_list}
        self.assertEqual(set(subscriptions), {"/vrpn_client_node/car3/pose", "/arena/reference/pose"})
        header = SimpleNamespace(stamp=SimpleNamespace(sec=5, nanosec=0), frame_id="/world")
        pose = SimpleNamespace(position=SimpleNamespace(x=0.2, y=0.3, z=0.0),
                               orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
        subscriptions["/vrpn_client_node/car3/pose"](SimpleNamespace(header=header, pose=pose))
        state = runtime.request("connect")
        observed = {body["id"]: body for body in state["mocap"]["bodies"]}
        self.assertTrue(observed["car3"]["online"])
        self.assertFalse(observed["car3"]["velocityAvailable"])
        self.assertEqual(observed["car3"]["frameId"], "world")
        self.assertFalse(state["bodies"][0]["online"])

        self.node.get_topic_names_and_types.return_value.append(
            ("/arena/new/pose", ["geometry_msgs/msg/PoseStamped"]))
        self.node.count_publishers.side_effect = lambda topic: int(topic != "/arena/reference/pose")
        eventually(lambda: {body["id"] for body in runtime.status()["mocap"]["bodies"]}
                   == {"/arena/new", "car3"}, timeout=3)
        self.node.destroy_subscription.assert_called_once()
        runtime.request("disconnect")

    def test_failed_subscription_cleans_up_before_retry(self):
        source = Ros2MocapSource(("car3",), "/vrpn")
        with patch.dict("sys.modules", self.modules):
            self.node.create_subscription.side_effect = RuntimeError("invalid topic")
            with self.assertRaisesRegex(RuntimeError, "invalid topic"):
                source.start()
            self.executor.shutdown.assert_called_once()
            self.node.destroy_node.assert_called_once()
            self.context.try_shutdown.assert_called_once()
            self.node.create_subscription.side_effect = None
            try:
                source.start()
                self.assertEqual(self.rclpy.init.call_count, 2)
            finally:
                source.stop()

    def test_missing_ros2_reports_connection_error(self):
        source = Ros2MocapSource(("car3",), "/vrpn")
        with patch.dict("sys.modules", {"rclpy": None}):
            with self.assertRaisesRegex(RuntimeError, "ROS 2 rclpy"):
                source.start()
        source.stop()
