"""ROS 2 motion-capture subscriptions for the web runtime."""

from functools import partial
from logging import getLogger
from threading import Event, Thread
import time

from swarm.infrastructure.ros_mocap import MocapStateBuffer
from swarm.web_bridge.mocap import FreshMocapMixin


class Ros2MocapSource(FreshMocapMixin, MocapStateBuffer):
    """Own a ROS 2 context and executor for one web connection."""

    def __init__(self, vehicle_ids, topic_prefix, timeout_s=0.5, *, discover=False):
        super().__init__(vehicle_ids, topic_prefix, timeout_s, discover=discover)
        self._context = None
        self._node = None
        self._executor = None
        self._thread = None
        self._stopping = Event()

    @staticmethod
    def _stamp_to_sec(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def start(self):
        if self._thread is not None:
            return
        try:
            import rclpy
            from geometry_msgs.msg import PoseStamped, TwistStamped
            from rclpy.context import Context
            from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
            from rclpy.qos import qos_profile_sensor_data
            from rclpy.signals import SignalHandlerOptions
        except ImportError as error:
            raise RuntimeError("无法加载 ROS 2 rclpy 或 geometry_msgs，请在 ROS 2 环境中启动网页服务") from error

        self._context = Context()
        try:
            # The HTTP service owns process signals and ROS arguments stay local to this node.
            rclpy.init(args=[], context=self._context, signal_handler_options=SignalHandlerOptions.NO)
            self._node = rclpy.create_node("swarm_web_bridge", context=self._context,
                                          use_global_arguments=False)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            def subscribe(kind, topic, callback):
                msg_type = PoseStamped if kind == "pose" else TwistStamped
                return self._node.create_subscription(msg_type, topic, callback,
                                                      qos_profile_sensor_data)

            if not self.discover:
                for vehicle_id in self.vehicle_ids:
                    prefix = "%s/%s" % (self.topic_prefix, vehicle_id)
                    subscribe("pose", prefix + "/pose", partial(self._handle_pose, vehicle_id))
                    subscribe("twist", prefix + "/twist", partial(self._handle_twist, vehicle_id))
            self._stopping.clear()
            thread = Thread(target=self._spin, args=(ExternalShutdownException, subscribe),
                            name="swarm-web-ros2", daemon=True)
            thread.start()
            self._thread = thread
        except Exception:
            self.stop()
            raise

    def _spin(self, external_shutdown, subscribe):
        next_scan = 0.0
        try:
            while not self._stopping.is_set() and self._context.ok():
                now = time.monotonic()
                if self.discover and now >= next_scan:
                    next_scan = now + 1.0
                    try:
                        published = ((name, types) for name, types in self._node.get_topic_names_and_types()
                                     if self._node.count_publishers(name) > 0)
                        self._refresh_discovery(published, subscribe, self._node.destroy_subscription)
                    except Exception as error:
                        getLogger(__name__).debug("ROS 2 topic discovery failed: %s", error)
                self._executor.spin_once(timeout_sec=0.1)
        except external_shutdown:
            pass

    def stop(self):
        # Finish callbacks before destroying subscriptions and their context.
        self._stopping.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None
        try:
            if self._executor is not None:
                self._executor.shutdown()
        finally:
            self._executor = None
            try:
                if self._node is not None:
                    self._node.destroy_node()
            finally:
                self._node = None
                if self._context is not None:
                    self._context.try_shutdown()
                    self._context = None
