#!/usr/bin/env python3
"""Mission for one warehouse robot: dock -> drop-off -> dock, through the doorway.
Reads a mission file (config/missions/<robot>.yaml: a `waypoints` list and a `route` of
waypoint names) and sends each leg to move_base with
actionlib, then logs "goal reached" or "goal FAILED" per leg. Runs the route once and exits.
No coordination: the robot plans on its own.
"""
import math
import actionlib
import rospy
import yaml
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


def make_goal(station):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.pose.position.x = station["x"]
    goal.target_pose.pose.position.y = station["y"]
    yaw = math.radians(station.get("yaw", 0.0))
    goal.target_pose.pose.orientation.z = math.sin(yaw / 2)
    goal.target_pose.pose.orientation.w = math.cos(yaw / 2)
    return goal


def main():
    rospy.init_node("mission_runner")
    with open(rospy.get_param("~mission_file")) as f:
        cfg = yaml.safe_load(f)
    robot = rospy.get_namespace().strip("/")
    stations = {w["name"]: w for w in cfg["waypoints"]}
    timeout = float(cfg.get("goal_timeout", 120))
    for step in cfg["route"]:
        if step not in stations:
            raise ValueError("route uses unknown waypoint '%s'" % step)

    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    rospy.loginfo("%s: waiting for move_base", robot)
    client.wait_for_server()
    rospy.sleep(float(cfg.get("start_delay", 5)))  # let amcl publish map -> odom

    reached = 0
    for i, step in enumerate(cfg["route"], 1):
        goal = make_goal(stations[step])
        goal.target_pose.header.stamp = rospy.Time.now()
        rospy.loginfo("%s: [%d/%d] going to %s", robot, i, len(cfg["route"]), step)
        client.send_goal(goal)
        done = client.wait_for_result(rospy.Duration(timeout))
        if rospy.is_shutdown():
            return
        if done and client.get_state() == GoalStatus.SUCCEEDED:
            reached += 1
            rospy.loginfo("%s: goal reached: %s", robot, step)
        else:
            if not done:
                client.cancel_goal()
            reason = "timeout" if not done else client.get_goal_status_text() or "aborted"
            rospy.logerr("%s: goal FAILED: %s (%s)", robot, step, reason)
        rospy.sleep(float(cfg.get("dwell", 2)))
    rospy.loginfo("%s: mission done, %d of %d goals reached", robot, reached, len(cfg["route"]))


if __name__ == "__main__":
    main()
