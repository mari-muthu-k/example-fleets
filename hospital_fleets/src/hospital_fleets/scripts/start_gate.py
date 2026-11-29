#!/usr/bin/env python3
"""Releases all mission_runners together once every cart is localized and ready.

Params:
  ~carts    list of cart namespaces (default [linen_bot, meal_bot, waste_bot])
  ~timeout  sim-time seconds to wait for every cart (default 120)

Subscribes: /<cart>/amcl_pose (localized = one message seen),
            /<cart>/mission/ready (std_msgs/Bool, latched, from mission_runner).
Publishes:  /start_gate/go (std_msgs/Bool, latched), once.
On timeout it logs one error per not-ready cart/node and never releases.
"""
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool


def main():
    rospy.init_node("start_gate")
    carts = list(rospy.get_param("~carts", ["linen_bot", "meal_bot", "waste_bot"]))
    timeout = float(rospy.get_param("~timeout", 120.0))
    localized = {c: False for c in carts}
    ready = {c: False for c in carts}

    def mark(d, c):
        def cb(_msg):
            d[c] = True
        return cb

    subs = []
    for c in carts:
        subs.append(rospy.Subscriber("/%s/amcl_pose" % c, PoseWithCovarianceStamped, mark(localized, c)))
        subs.append(rospy.Subscriber("/%s/mission/ready" % c, Bool, mark(ready, c)))
    go_pub = rospy.Publisher("/start_gate/go", Bool, queue_size=1, latch=True)

    # sim time: wait for /clock (Time.now() is 0 until the first message)
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        rospy.sleep(0.1)
    deadline = rospy.Time.now() + rospy.Duration(timeout)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if all(localized.values()) and all(ready.values()):
            go_pub.publish(True)
            rospy.loginfo("start_gate: all %d carts localized and ready, released", len(carts))
            rospy.spin()
            return
        if rospy.Time.now() >= deadline:
            for c in carts:
                if not localized[c]:
                    rospy.logerr("start_gate: %s not localized (no /%s/amcl_pose) after %.0f s", c, c, timeout)
                if not ready[c]:
                    rospy.logerr("start_gate: %s/mission_runner not ready (no /%s/mission/ready) after %.0f s",
                                 c, c, timeout)
            rospy.spin()  # never release; log nothing more
            return
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            return


if __name__ == "__main__":
    main()