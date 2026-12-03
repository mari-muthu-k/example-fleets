#!/usr/bin/env python3
"""Watches the single-lane corridor and reports Deadlocks, Collisions, aborted goals and Trips.

It only observes: it never publishes a velocity, goal or pose for any cart.

Params:
  ~config             corridor_config.yaml (default: <package>/config/corridor_config.yaml)
  ~deadlock_timeout   sim seconds without progress before a cart is stuck (default 30)
  ~carts              cart names (default [linen_bot, meal_bot])
  ~sizes              {cart: [length, width]} footprints in metres
  ~collision_margin   m added to each cart's length and width (default 0.02)

Inputs:  /world/hospital_fleets/dynamic_pose/info (tf2_msgs/TFMessage, bridged from gz.msgs.Pose_V by ros_gz_bridge),
         /<cart>/mission/goal (geometry_msgs/PoseStamped, published by mission_runner for every goal it sends),
         /<cart>/navigate_to_pose/_action/status (action_msgs/GoalStatusArray, Nav2)
Output:  /corridor_watch/summary (hospital_fleets/CorridorSummary, every 1 s sim time)

Collisions use footprint overlap only. The URDF has no contact sensor, so there is no
/gazebo/contacts to read. The carts are real boxes, so true contact means the footprints
touch; the small margin makes that register as an overlap.
"""
import itertools
import math
import os
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from tf2_msgs.msg import TFMessage

# Run via catkin's devel wrapper, sys.path[0] is devel/lib; import the modules next to this file.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from corridor_axis import CorridorAxis
from corridor_config import ConfigError, CorridorConfig
from deadlock_tracker import DeadlockDetector
from footprint_overlap import overlap, yaw_from_quat
from hospital_fleets.msg import CorridorSummary

from rclpy.logging import get_logger as _doctor_ros_get_logger
from rclpy.executors import MultiThreadedExecutor


def _doctor_ros_dict_parameter(node, name, default):
    """ROS 1 dict parameter: the nested ``<name>.<key>`` parameters, merged over ``default``.

    ROS 2 has no dict parameter type; a launch file passes a mapping as nested
    parameters. Each key given at launch is declared and read. rclpy keeps the
    launch values in Node._parameter_overrides; it has no public getter.
    """
    prefix = name + "."
    values = dict(default)
    for key in sorted(getattr(node, "_parameter_overrides", {})):
        if key.startswith(prefix):
            if node.has_parameter(key):
                values[key[len(prefix):]] = node.get_parameter(key).value
            else:
                values[key[len(prefix):]] = node.declare_parameter(key).value
    return values


def _doctor_ros_message(msg_type, *args):
    """ROS 1 publish(*args): a message instance is used as is, other values fill the fields in order."""
    if len(args) == 1 and isinstance(args[0], msg_type):
        return args[0]
    return msg_type(**dict(zip(msg_type.get_fields_and_field_types(), args)))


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


DEFAULT_SIZES = {"linen_bot": [0.70, 0.50], "meal_bot": [0.60, 0.48]}
MIN_DIRECTION_DIFF = 0.5  # m of along-axis difference below which a goal is not tracked
ACTIVE_STATES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
ABORTED = GoalStatus.STATUS_ABORTED


def fmt_t(t):
    return "unavailable" if t is None else "%.1fs" % t


class CorridorWatch(Node):
    def __init__(self):
        super().__init__('corridor_watch')
        _doctor_ros_spin_in_background(self)
        self.lock = threading.RLock()
        self.carts = list(self.declare_parameter('carts', ["linen_bot", "meal_bot"]).value)
        self.margin = float(self.declare_parameter('collision_margin', 0.02).value)
        sizes = dict(DEFAULT_SIZES)
        sizes.update(_doctor_ros_dict_parameter(self, 'sizes', {}))
        self.sizes = {c: (float(sizes[c][0]) + self.margin, float(sizes[c][1]) + self.margin)
                      for c in self.carts}

        path = self.declare_parameter('config', get_package_share_directory("hospital_fleets") + "/config/corridor_config.yaml").value
        self.config = CorridorConfig.load(path)  # ConfigError handled by main()
        self.axis = CorridorAxis(self.config)

        timeout = self.declare_parameter('deadlock_timeout', None).value
        if (isinstance(timeout, bool) or not isinstance(timeout, (int, float))
                or not math.isfinite(timeout) or timeout <= 0):
            self.get_logger().warning("[corridor_watch] deadlock_timeout is missing or invalid (%r), using 30 s" % (timeout,))
            timeout = 30.0
        self.timeout = float(timeout)
        self.detector = DeadlockDetector(self.axis, self.timeout)

        self.poses = {}               # cart -> (x, y, yaw)
        self.goal_progress = {}       # cart -> (goal_seq, along-axis progress of goal), not yet resolved
        self.goal_id = {}             # cart -> sequence number of the goal that defines the direction
        self.goal_stamp = {}          # cart -> stamp (s) of the goal that defines the direction
        self.goal_seq = 0
        self.direction = {}           # cart -> +1 / -1 / None
        self.tracked_active = set()   # carts whose current goal has appeared as active in a status array
        self.aborted_ids = set()
        self.entry_side = {}          # cart -> -1 west / +1 east while inside the corridor
        self.inside = {c: False for c in self.carts}
        self.overlapping = set()
        self.deadlock_open = False
        self.trips = self.deadlocks = self.collisions = self.aborted_goals = 0
        self.stuck_time = 0.0
        self.last_tick = None
        self.last_pub = None
        self.last_log = None
        self.unavailable_reported = False
        self.shutdown_done = False

        self.pub = self.create_publisher(CorridorSummary, "/corridor_watch/summary", QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        # World poses come from the ros_gz_bridge of /world/hospital_fleets/dynamic_pose/info (started in hospital_sim.launch.xml).
        self.create_subscription(TFMessage, "/world/hospital_fleets/dynamic_pose/info", self.on_models, QoSProfile(depth=10))
        for c in self.carts:
            self.create_subscription(PoseStamped, "/%s/mission/goal" % c, lambda msg, _arg=c: self.on_goal(msg, _arg), QoSProfile(depth=10))
            self.create_subscription(GoalStatusArray, "/%s/navigate_to_pose/_action/status" % c, lambda msg, _arg=c: self.on_status(msg, _arg), QoSProfile(depth=10))

    # ---- helpers -------------------------------------------------------
    def sim_t(self):
        now = self.get_clock().now()
        return None if _doctor_ros_is_zero(now) else _doctor_ros_to_sec(now)

    def say(self, text):
        self.get_logger().info("[corridor_watch] t=%s %s" % (fmt_t(self.sim_t()), text))

    def summary_msg(self):
        m = CorridorSummary()
        m.trips, m.deadlocks, m.collisions = self.trips, self.deadlocks, self.collisions
        m.aborted_goals, m.stuck_time = self.aborted_goals, self.stuck_time
        return m

    def summary_text(self, prefix):
        return "%s t=%s trips=%d deadlocks=%d collisions=%d aborted_goals=%d stuck_time=%.1fs" % (
            prefix, fmt_t(self.sim_t()), self.trips, self.deadlocks, self.collisions,
            self.aborted_goals, self.stuck_time)

    def publish_summary(self):
        self.pub.publish(_doctor_ros_message(CorridorSummary, self.summary_msg()))

    def log_summary(self, prefix="[corridor_watch] SUMMARY"):
        self.get_logger().info(self.summary_text(prefix))

    # ---- callbacks -----------------------------------------------------
    def on_models(self, msg):
        with self.lock:
            for tf in msg.transforms:
                name = tf.child_frame_id
                if name in self.sizes:  # the model entry; its links have other names
                    t, q = tf.transform.translation, tf.transform.rotation
                    self.poses[name] = (t.x, t.y, yaw_from_quat(q.x, q.y, q.z, q.w))
            for c in self.carts:  # resolve goals that arrived before the first pose
                if c in self.goal_progress and c in self.poses:
                    self._resolve_goal(c)

    def on_goal(self, msg, cart):
        p = msg.pose.position
        with self.lock:
            self.goal_seq += 1
            self.goal_id[cart] = self.goal_seq
            self.goal_stamp[cart] = _doctor_ros_to_sec(msg.header.stamp)
            self.tracked_active.discard(cart)
            self.goal_progress[cart] = (self.goal_seq, self.axis.progress(p.x, p.y))
            self.direction[cart] = None
            if cart in self.poses:
                self._resolve_goal(cart)

    def _resolve_goal(self, cart):
        gid, gp = self.goal_progress.pop(cart)
        if self.goal_id.get(cart) != gid:
            return
        x, y, _ = self.poses[cart]
        diff = gp - self.axis.progress(x, y)
        self.direction[cart] = None if abs(diff) < MIN_DIRECTION_DIFF else (1 if diff > 0 else -1)

    def on_status(self, msg, cart):
        with self.lock:
            current = self.goal_id.get(cart)
            stamp = self.goal_stamp.get(cart)
            current_active = False
            for st in msg.status_list:
                gid = bytes(st.goal_info.goal_id.uuid)
                if st.status == ABORTED and gid not in self.aborted_ids:
                    self.aborted_ids.add(gid)
                    self.aborted_goals += 1
                    self.say("ABORTED %s" % cart)
                # Nav2 accepts a goal after mission_runner published it, so a status entry
                # stamped at or after the goal's stamp belongs to the current goal.
                if (current is not None and st.status in ACTIVE_STATES
                        and _doctor_ros_to_sec(st.goal_info.stamp) >= stamp):
                    current_active = True
            if current_active:
                self.tracked_active.add(cart)
            # clear the direction once the current goal is no longer active
            elif current is not None and cart in self.tracked_active:
                self.tracked_active.discard(cart)
                self.direction[cart] = None
                self.goal_progress.pop(cart, None)

    # ---- periodic evaluation -------------------------------------------
    def tick(self):
        with self.lock:
            t = self.sim_t()
            if t is None:
                if not self.unavailable_reported:
                    self.get_logger().info("[corridor_watch] sim time unavailable")
                    self.unavailable_reported = True
                self.last_tick = None
                return
            if self.unavailable_reported:
                self.get_logger().info("[corridor_watch] sim time available again")
                self.unavailable_reported = False
                self.last_tick = None
            dt = 0.0 if self.last_tick is None else max(0.0, t - self.last_tick)
            if self.last_tick is not None and t == self.last_tick:
                return  # sim time did not advance
            self.last_tick = t

            for c in self.carts:
                if c in self.poses:
                    x, y, _ = self.poses[c]
                    self.detector.update_cart(c, t, x, y, self.direction.get(c))
                    self._track_trip(c, x, y)

            is_open, stuck_inside, any_stuck, queued = self.detector.evaluate(t)
            if is_open and not self.deadlock_open:
                self.deadlocks += 1
                line = "DEADLOCK %s" % ", ".join(stuck_inside)
                if queued:
                    line += " (queued: %s)" % ", ".join(queued)
                self.say(line)
            self.deadlock_open = is_open
            if any_stuck:
                self.stuck_time += dt

            self._check_collisions()

            if self.last_pub is None or t - self.last_pub >= 1.0:
                self.last_pub = t
                self.publish_summary()
            if self.last_log is None:
                self.last_log = t
            elif t - self.last_log >= 10.0:
                self.last_log = t
                self.log_summary()

    def _side(self, x, y):
        p = self.axis.progress(x, y)
        return -1 if p < (self.axis.mouth_west + self.axis.mouth_east) / 2.0 else 1

    def _track_trip(self, c, x, y):
        inside = self.axis.inside_corridor(x, y)
        if inside and not self.inside[c]:
            self.entry_side[c] = self._side(x, y)
        elif not inside and self.inside[c]:
            entered = self.entry_side.pop(c, None)
            if entered is not None and entered != self._side(x, y):
                self.trips += 1
        self.inside[c] = inside

    def _check_collisions(self):
        now_overlapping = set()
        for a, b in itertools.combinations(sorted(self.poses), 2):
            if overlap(self.poses[a], self.sizes[a], self.poses[b], self.sizes[b]):
                now_overlapping.add((a, b))
        for pair in sorted(now_overlapping - self.overlapping):
            self.collisions += 1
            self.say("COLLISION %s %s" % pair)
        self.overlapping = now_overlapping

    def on_shutdown(self):
        with self.lock:
            if self.shutdown_done:
                return
            self.shutdown_done = True
            self.log_summary("[corridor_watch] FINAL SUMMARY")
            sys.stdout.flush()


def main():
    rclpy.init()
    try:
        watch = CorridorWatch()
    except ConfigError as e:
        _doctor_ros_get_logger('corridor_watch').error("[corridor_watch] invalid corridor config, field '%s': %s" % (e.field, e.reason))
        rclpy.try_shutdown()
        sys.exit(1)
    rclpy.get_default_context().on_shutdown(watch.on_shutdown)
    with watch.lock:
        watch.log_summary()  # all zeros at start
        watch.publish_summary()
    # Wall-clock loop so it keeps running (and can report) while sim time is missing.
    while rclpy.ok():
        watch.tick()
        time.sleep(0.05)


if __name__ == "__main__":
    main()
