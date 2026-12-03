#!/usr/bin/env python3
"""Releases all mission_runners together once every cart is localized and ready.

Params:
  ~carts    list of cart namespaces (default [linen_bot, meal_bot])
  ~timeout  sim-time seconds to wait for every cart (default 120)

Subscribes: /<cart>/amcl_pose (localized = one message seen),
            /<cart>/mission/ready (std_msgs/Bool, latched, from mission_runner).
Publishes:  /start_gate/go (std_msgs/Bool, latched), once.
On timeout it logs one error per not-ready cart/node and never releases.
"""
import rclpy
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool

from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
import threading
from rclpy.executors import MultiThreadedExecutor


def _doctor_ros_message(msg_type, *args):
    """ROS 1 publish(*args): a message instance is used as is, other values fill the fields in order."""
    if len(args) == 1 and isinstance(args[0], msg_type):
        return args[0]
    return msg_type(**dict(zip(msg_type.get_fields_and_field_types(), args)))


class _DoctorRosRate:
    """ROS 1 Rate driven by the node clock, so it follows simulated time."""

    def __init__(self, node, hz):
        self._clock = node.get_clock()
        self._period = Duration(seconds=1.0 / float(hz))
        self._next = self._clock.now() + self._period

    def sleep(self):
        now = self._clock.now()
        remaining = self._next - now
        if remaining.nanoseconds > 0:
            self._clock.sleep_for(remaining)
            self._next = self._next + self._period
        elif -remaining.nanoseconds > self._period.nanoseconds:
            self._next = now + self._period  # late by more than a period: restart
        else:
            self._next = self._next + self._period


def _doctor_ros_spin_in_background(node):
    """Spin ``node`` in a MultiThreadedExecutor on a daemon thread.

    ROS 1 ran callbacks on their own threads. In ROS 2 they only run while an
    executor spins, so a script that blocks its main thread needs this.
    """
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    def _run():
        try:
            executor.spin()
        except Exception:
            pass  # the context was shut down while spinning

    threading.Thread(target=_run, daemon=True).start()
    return executor


def _doctor_ros_wait_for_shutdown():
    """Block until rclpy shuts down (replaces ROS 1 spin() next to a background executor)."""
    event = threading.Event()
    while rclpy.ok():
        event.wait(0.1)


def _doctor_ros_to_sec(value):
    """ROS 1 to_sec() for an rclpy Time or Duration and for a builtin_interfaces message."""
    nanoseconds = getattr(value, "nanoseconds", None)
    if nanoseconds is not None:
        return nanoseconds / 1e9
    return value.sec + value.nanosec / 1e9


def _doctor_ros_is_zero(value):
    """ROS 1 is_zero()."""
    return _doctor_ros_to_sec(value) == 0



def main():
    rclpy.init()
    node = rclpy.create_node('start_gate')
    _doctor_ros_spin_in_background(node)
    carts = list(node.declare_parameter('carts', ["linen_bot", "meal_bot"]).value)
    timeout = float(node.declare_parameter('timeout', 120.0).value)
    localized = {c: False for c in carts}
    ready = {c: False for c in carts}

    def mark(d, c):
        def cb(_msg):
            d[c] = True
        return cb

    subs = []
    for c in carts:
        # NOTE(doctor-ros): no queue_size was given, so this subscriber uses the default depth 10
        subs.append(node.create_subscription(PoseWithCovarianceStamped, "/%s/amcl_pose" % c, mark(localized, c), QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)))
        # NOTE(doctor-ros): no queue_size was given, so this subscriber uses the default depth 10
        subs.append(node.create_subscription(Bool, "/%s/mission/ready" % c, mark(ready, c), QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)))
    go_pub = node.create_publisher(Bool, "/start_gate/go", QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))

    # sim time: wait for /clock (Time.now() is 0 until the first message)
    while rclpy.ok() and _doctor_ros_is_zero(node.get_clock().now()):
        node.get_clock().sleep_for(Duration(seconds=0.1))
    deadline = node.get_clock().now() + Duration(seconds=timeout)

    rate = _DoctorRosRate(node, 10)
    while rclpy.ok():
        if all(localized.values()) and all(ready.values()):
            go_pub.publish(_doctor_ros_message(Bool, True))
            node.get_logger().info("start_gate: all %d carts localized and ready, released" % (len(carts),))
            _doctor_ros_wait_for_shutdown()
            return
        if node.get_clock().now() >= deadline:
            for c in carts:
                if not localized[c]:
                    node.get_logger().error("start_gate: %s not localized (no /%s/amcl_pose) after %.0f s" % (c, c, timeout))
                if not ready[c]:
                    node.get_logger().error("start_gate: %s/mission_runner not ready (no /%s/mission/ready) after %.0f s" % (c, c, timeout))
            _doctor_ros_wait_for_shutdown()  # never release; log nothing more
            return
        try:
            rate.sleep()
        except ExternalShutdownException:
            return


if __name__ == "__main__":
    main()