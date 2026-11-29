#!/usr/bin/env python3
"""Autonomous mission loop for one hospital service cart.

Reads a mission file (config/missions/<robot>.yaml), then drives a route of stations
with move_base, waiting out the dwell time at each stop. No cargo, no coordination:
the cart plans on its own.

Publishes (in the robot's namespace):
  mission/status  std_msgs/String  human-readable state, e.g. "[3/6] -> East corridor mouth"
  mission/ready   std_msgs/Bool    latched; only with ~use_start_gate: move_base is up, waiting for the gate
"""
import math

import actionlib
import rospy
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty


class MissionRunner:
    def __init__(self):
        with open(rospy.get_param("~mission_file")) as f:
            self.cfg = yaml.safe_load(f)
        self.robot = rospy.get_namespace().strip("/")
        self.stations = self.cfg["stations"]
        self.route = self.cfg["route"]
        self.loop = self.cfg.get("loop", True)
        self.goal_timeout = float(self.cfg.get("goal_timeout", 240))
        self.retries = int(self.cfg.get("retries", 2))
        self._validate()

        self.status_pub = rospy.Publisher("mission/status", String, queue_size=1, latch=True)

        self.use_start_gate = rospy.get_param("~use_start_gate", False)
        if self.use_start_gate:
            self.ready_pub = rospy.Publisher("mission/ready", Bool, queue_size=1, latch=True)

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.clear_costmaps = rospy.ServiceProxy("move_base/clear_costmaps", Empty)
        self.cmd_vel = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        self.backoff_dist = float(self.cfg.get("backoff_distance", 0.3))

    def _validate(self):
        for step in self.route:
            if step["station"] not in self.stations:
                raise ValueError("route uses unknown station '%s'" % step["station"])

    # ------------------------------------------------------------------
    def status(self, text):
        rospy.loginfo("[%s] %s", self.cfg["mission"], text)
        self.status_pub.publish(text)

    def back_off(self):
        """Creep backwards to escape a wedge (e.g. a cart corner touching a wall).
        move_base cannot do this itself: once the footprint touches an obstacle every
        trajectory is in collision, so the DWA planner and rotate-recovery both fail."""
        speed = 0.08
        end = rospy.Time.now() + rospy.Duration(self.backoff_dist / speed)
        cmd = Twist()
        cmd.linear.x = -speed
        rate = rospy.Rate(10)
        while rospy.Time.now() < end and not rospy.is_shutdown():
            self.cmd_vel.publish(cmd)
            rate.sleep()
        self.cmd_vel.publish(Twist())

    def goto(self, station):
        s = self.stations[station]
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.pose.position.x = s["x"]
        goal.target_pose.pose.position.y = s["y"]
        yaw = math.radians(s.get("yaw", 0.0))
        goal.target_pose.pose.orientation.z = math.sin(yaw / 2)
        goal.target_pose.pose.orientation.w = math.cos(yaw / 2)

        for attempt in range(1 + self.retries):
            goal.target_pose.header.stamp = rospy.Time.now()
            self.client.send_goal(goal)
            done = self.client.wait_for_result(rospy.Duration(self.goal_timeout))
            if done and self.client.get_state() == GoalStatus.SUCCEEDED:
                return True
            if rospy.is_shutdown():  # container stopping mid-leg: not a navigation failure
                return False
            if not done:
                self.client.cancel_goal()
            reason = "timeout" if not done else self.client.get_goal_status_text() or "aborted"
            rospy.logwarn("%s: attempt %d to reach '%s' failed (%s); backing off and clearing costmaps",
                          self.cfg["mission"], attempt + 1, station, reason)
            self.back_off()
            try:
                self.clear_costmaps()
            except rospy.ServiceException:
                pass
            rospy.sleep(3.0)
        return False

    # ------------------------------------------------------------------
    def run(self):
        self.status("waiting for move_base")
        self.client.wait_for_server()
        if self.use_start_gate:
            self.ready_pub.publish(True)
            self.status("ready, waiting for /start_gate/go")
            rospy.wait_for_message("/start_gate/go", Bool)  # latched; raises on shutdown
        rospy.sleep(float(self.cfg.get("start_delay", 0)))

        cycle = 0
        while not rospy.is_shutdown():
            cycle += 1
            self.status("cycle %d started" % cycle)
            for i, step in enumerate(self.route, 1):
                if rospy.is_shutdown():
                    return
                prefix = "[%d/%d]" % (i, len(self.route))
                name = self.stations[step["station"]].get("label", step["station"])
                self.status("%s -> %s" % (prefix, name))
                if not self.goto(step["station"]):
                    if rospy.is_shutdown():
                        return
                    self.status("%s could not reach %s, skipping" % (prefix, name))
                    continue
                self.status("%s @ %s" % (prefix, name))
                rospy.sleep(float(step.get("dwell", 5)))
            self.status("cycle %d complete" % cycle)
            if not self.loop:
                return
            rospy.sleep(float(self.cfg.get("cycle_pause", 10)))


if __name__ == "__main__":
    rospy.init_node("mission_runner")
    try:
        MissionRunner().run()
    except rospy.ROSInterruptException:
        pass  # container stopping: exit quietly
