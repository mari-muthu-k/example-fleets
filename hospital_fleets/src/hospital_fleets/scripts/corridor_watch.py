#!/usr/bin/env python3
"""Watches the single-lane corridor and reports Deadlocks, Collisions, aborted goals and Trips.

It only observes: it never publishes a velocity, goal or pose for any cart.

Params:
  ~config             corridor_config.yaml (default: <package>/config/corridor_config.yaml)
  ~deadlock_timeout   sim seconds without progress before a cart is stuck (default 30)
  ~carts              cart names (default [linen_bot, meal_bot, waste_bot])
  ~sizes              {cart: [length, width]} footprints in metres
  ~collision_margin   m added to each cart's length and width (default 0.02)

Inputs:  /gazebo/model_states, /<cart>/move_base/goal, /<cart>/move_base/status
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

import rospkg
import rospy
from actionlib_msgs.msg import GoalStatusArray
from gazebo_msgs.msg import ModelStates
from move_base_msgs.msg import MoveBaseActionGoal

# Run via catkin's devel wrapper, sys.path[0] is devel/lib; import the modules next to this file.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from corridor_axis import CorridorAxis
from corridor_config import ConfigError, CorridorConfig
from deadlock_tracker import DeadlockDetector
from footprint_overlap import overlap, yaw_from_quat
from hospital_fleets.msg import CorridorSummary

DEFAULT_SIZES = {"linen_bot": [0.70, 0.50], "meal_bot": [0.60, 0.48], "waste_bot": [0.55, 0.44]}
MIN_DIRECTION_DIFF = 0.5  # m of along-axis difference below which a goal is not tracked
ACTIVE_STATES = (0, 1, 6, 7)  # PENDING, ACTIVE, PREEMPTING, RECALLING
ABORTED = 4


def fmt_t(t):
    return "unavailable" if t is None else "%.1fs" % t


class CorridorWatch:
    def __init__(self):
        self.lock = threading.RLock()
        self.carts = list(rospy.get_param("~carts", ["linen_bot", "meal_bot", "waste_bot"]))
        self.margin = float(rospy.get_param("~collision_margin", 0.02))
        sizes = dict(DEFAULT_SIZES)
        sizes.update(rospy.get_param("~sizes", {}))
        self.sizes = {c: (float(sizes[c][0]) + self.margin, float(sizes[c][1]) + self.margin)
                      for c in self.carts}

        path = rospy.get_param(
            "~config", rospkg.RosPack().get_path("hospital_fleets") + "/config/corridor_config.yaml")
        self.config = CorridorConfig.load(path)  # ConfigError handled by main()
        self.axis = CorridorAxis(self.config)

        timeout = rospy.get_param("~deadlock_timeout", None)
        if (isinstance(timeout, bool) or not isinstance(timeout, (int, float))
                or not math.isfinite(timeout) or timeout <= 0):
            rospy.logwarn("[corridor_watch] deadlock_timeout is missing or invalid (%r), using 30 s", timeout)
            timeout = 30.0
        self.timeout = float(timeout)
        self.detector = DeadlockDetector(self.axis, self.timeout)

        self.poses = {}               # cart -> (x, y, yaw)
        self.goal_progress = {}       # cart -> (goal_id, along-axis progress of goal), not yet resolved
        self.goal_id = {}             # cart -> id of the goal that defines the direction
        self.direction = {}           # cart -> +1 / -1 / None
        self.seen_in_status = set()   # goal ids that have appeared in a status array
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

        self.pub = rospy.Publisher("/corridor_watch/summary", CorridorSummary, queue_size=1, latch=True)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_models, queue_size=1)
        for c in self.carts:
            rospy.Subscriber("/%s/move_base/goal" % c, MoveBaseActionGoal, self.on_goal, c, queue_size=10)
            rospy.Subscriber("/%s/move_base/status" % c, GoalStatusArray, self.on_status, c, queue_size=10)

    # ---- helpers -------------------------------------------------------
    def sim_t(self):
        now = rospy.Time.now()
        return None if now.is_zero() else now.to_sec()

    def say(self, text):
        rospy.loginfo("[corridor_watch] t=%s %s" % (fmt_t(self.sim_t()), text))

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
        self.pub.publish(self.summary_msg())

    def log_summary(self, prefix="[corridor_watch] SUMMARY"):
        rospy.loginfo(self.summary_text(prefix))

    # ---- callbacks -----------------------------------------------------
    def on_models(self, msg):
        with self.lock:
            for name, pose in zip(msg.name, msg.pose):
                if name in self.sizes:
                    q = pose.orientation
                    self.poses[name] = (pose.position.x, pose.position.y,
                                        yaw_from_quat(q.x, q.y, q.z, q.w))
            for c in self.carts:  # resolve goals that arrived before the first pose
                if c in self.goal_progress and c in self.poses:
                    self._resolve_goal(c)

    def on_goal(self, msg, cart):
        p = msg.goal.target_pose.pose.position
        with self.lock:
            self.goal_id[cart] = msg.goal_id.id
            self.goal_progress[cart] = (msg.goal_id.id, self.axis.progress(p.x, p.y))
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
            current_state = None
            for st in msg.status_list:
                gid = st.goal_id.id
                self.seen_in_status.add(gid)
                if st.status == ABORTED and gid not in self.aborted_ids:
                    self.aborted_ids.add(gid)
                    self.aborted_goals += 1
                    self.say("ABORTED %s" % cart)
                if gid == current:
                    current_state = st.status
            # clear the direction once the current goal is terminal (or has dropped out of the list)
            if current is not None and current in self.seen_in_status and current_state not in ACTIVE_STATES:
                self.direction[cart] = None
                self.goal_progress.pop(cart, None)

    # ---- periodic evaluation -------------------------------------------
    def tick(self):
        with self.lock:
            t = self.sim_t()
            if t is None:
                if not self.unavailable_reported:
                    rospy.loginfo("[corridor_watch] sim time unavailable")
                    self.unavailable_reported = True
                self.last_tick = None
                return
            if self.unavailable_reported:
                rospy.loginfo("[corridor_watch] sim time available again")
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
    rospy.init_node("corridor_watch")
    try:
        watch = CorridorWatch()
    except ConfigError as e:
        rospy.logerr("[corridor_watch] invalid corridor config, field '%s': %s", e.field, e.reason)
        rospy.signal_shutdown("invalid corridor config")
        sys.exit(1)
    rospy.on_shutdown(watch.on_shutdown)
    with watch.lock:
        watch.log_summary()  # all zeros at start
        watch.publish_summary()
    # Wall-clock loop so it keeps running (and can report) while sim time is missing.
    while not rospy.is_shutdown():
        watch.tick()
        time.sleep(0.05)


if __name__ == "__main__":
    main()
