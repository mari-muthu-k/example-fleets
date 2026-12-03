#!/usr/bin/env python3
"""Print a live status table of every robot running a mission.

  rosrun hospital_fleets fleet_monitor.py            # refresh every 5 s
  rosrun hospital_fleets fleet_monitor.py _once:=true
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
import tf2_ros
from std_msgs.msg import String

import uuid
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.clock import ClockType
import threading
from rclpy.executors import MultiThreadedExecutor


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



class FleetMonitor(Node):
    def __init__(self):
        super().__init__('fleet_monitor' + '_' + uuid.uuid4().hex[:8])
        _doctor_ros_spin_in_background(self)
        self.status, self.subs = {}, []
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf)

    def discover(self):
        for topic, _ in self.get_topic_names_and_types():
            if topic.endswith("/mission/status"):
                robot = topic.split("/")[1]
                if robot not in self.status:
                    self.status[robot] = "?"
                    # NOTE(doctor-ros): no queue_size was given, so this subscriber uses the default depth 10
                    self.subs.append(self.create_subscription(String, topic, lambda msg, _arg=(self.status, robot): self.cb(msg, _arg), QoSProfile(depth=10)))

    @staticmethod
    def cb(msg, args):
        store, robot = args
        store[robot] = msg.data

    def pose(self, robot):
        try:
            t = self.buf.lookup_transform("map", robot + "/base_footprint", Time(seconds=0, clock_type=ClockType.ROS_TIME))
            return "(%6.2f, %6.2f)" % (t.transform.translation.x, t.transform.translation.y)
        except tf2_ros.TransformException:
            return "(   ?  ,    ?  )"

    def print_table(self):
        print("\n=== hospital_fleets @ sim t=%.0fs ===" % _doctor_ros_to_sec(self.get_clock().now()))
        for robot in sorted(self.status):
            print("%-10s %s  %s" % (robot, self.pose(robot), self.status[robot][:60]))


if __name__ == "__main__":
    rclpy.init()
    mon = FleetMonitor()
    once = mon.declare_parameter('once', False).value
    mon.get_clock().sleep_for(Duration(seconds=1.0))
    while rclpy.ok():
        mon.discover()
        mon.get_clock().sleep_for(Duration(seconds=1.0))
        mon.print_table()
        if once:
            break
        mon.get_clock().sleep_for(Duration(seconds=float(mon.declare_parameter('period', 5.0).value)))
