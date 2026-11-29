#!/usr/bin/env python3
"""Print a live status table of every robot running a mission.

  rosrun hospital_fleets fleet_monitor.py            # refresh every 5 s
  rosrun hospital_fleets fleet_monitor.py _once:=true
"""
import rospy
import tf2_ros
from std_msgs.msg import String


class FleetMonitor:
    def __init__(self):
        self.status, self.subs = {}, []
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf)

    def discover(self):
        for topic, _ in rospy.get_published_topics():
            if topic.endswith("/mission/status"):
                robot = topic.split("/")[1]
                if robot not in self.status:
                    self.status[robot] = "?"
                    self.subs.append(rospy.Subscriber(topic, String, self.cb, (self.status, robot)))

    @staticmethod
    def cb(msg, args):
        store, robot = args
        store[robot] = msg.data

    def pose(self, robot):
        try:
            t = self.buf.lookup_transform("map", robot + "/base_footprint", rospy.Time(0))
            return "(%6.2f, %6.2f)" % (t.transform.translation.x, t.transform.translation.y)
        except tf2_ros.TransformException:
            return "(   ?  ,    ?  )"

    def print_table(self):
        print("\n=== hospital_fleets @ sim t=%.0fs ===" % rospy.Time.now().to_sec())
        for robot in sorted(self.status):
            print("%-10s %s  %s" % (robot, self.pose(robot), self.status[robot][:60]))


if __name__ == "__main__":
    rospy.init_node("fleet_monitor", anonymous=True)
    mon = FleetMonitor()
    once = rospy.get_param("~once", False)
    rospy.sleep(1.0)
    while not rospy.is_shutdown():
        mon.discover()
        rospy.sleep(1.0)
        mon.print_table()
        if once:
            break
        rospy.sleep(float(rospy.get_param("~period", 5.0)))
