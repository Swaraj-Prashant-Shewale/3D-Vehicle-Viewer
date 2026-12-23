"""Minimal stand-ins for rclpy / sensor_msgs / nav_msgs / zed_msgs so ros2_bridge.py can be imported and driven on a
machine without ROS. They only model the calls the bridge makes; they do NOT validate real ROS behaviour."""
import sys
import types
from types import SimpleNamespace as NS


class _Log:
    def __init__(self):
        self.lines = []

    def _add(self, lvl, m, **kw):
        self.lines.append((lvl, m))

    def info(self, m, **kw): self._add("info", m)
    def warn(self, m, **kw): self._add("warn", m)
    def error(self, m, **kw): self._add("error", m)


class ParameterAlreadyDeclaredException(Exception):
    """Real rclpy raises this when a node declares the same parameter name twice; the bridge must never do that."""


class FakeNode:
    overrides: dict = {}

    def __init__(self, name):
        self.subs, self.timers, self._log = [], [], _Log()
        self._declared = set()

    def declare_parameter(self, name, default=None, descriptor=None):
        assert descriptor is None or descriptor.dynamic_typing is True
        if name in self._declared:
            raise ParameterAlreadyDeclaredException(name)
        self._declared.add(name)
        return NS(value=FakeNode.overrides.get(name, default))

    @property
    def _parameter_overrides(self):  # what rclpy Humble keeps: every given setting, name -> Parameter (only .value is used)
        return {k: NS(value=v) for k, v in FakeNode.overrides.items()}

    def create_subscription(self, typ, topic, cb, qos):
        sub = (typ, topic, cb, qos)
        self.subs.append(sub)
        return sub

    def destroy_subscription(self, sub):
        self.subs.remove(sub)

    def create_timer(self, period, cb):
        self.timers.append((period, cb))

    def get_logger(self):
        return self._log

    def get_clock(self):
        import time
        return NS(now=lambda: NS(nanoseconds=int(time.time() * 1e9)))

    def destroy_node(self):
        self.destroyed = True


def install():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    class _Enum:
        BEST_EFFORT = RELIABLE = KEEP_LAST = 1

    mod("rclpy", init=lambda **k: None, spin=lambda n: None, shutdown=lambda: None, ok=lambda: False)
    sys.modules["rclpy"].node = mod("rclpy.node", Node=FakeNode)
    mod("rclpy.qos", QoSProfile=lambda **k: NS(**k), ReliabilityPolicy=_Enum, HistoryPolicy=_Enum)
    mod("rcl_interfaces"); mod("rcl_interfaces.msg", ParameterDescriptor=lambda **k: NS(**k))
    mod("rclpy.executors", ExternalShutdownException=type("ExternalShutdownException", (Exception,), {}))
    mod("sensor_msgs"); mod("sensor_msgs.msg", PointCloud2=type("PointCloud2", (), {}), Image=type("Image", (), {}), CameraInfo=type("CameraInfo", (), {}))
    mod("nav_msgs"); mod("nav_msgs.msg", Odometry=type("Odometry", (), {}))
    mod("zed_msgs"); mod("zed_msgs.msg", ObjectsStamped=type("ObjectsStamped", (), {}))
