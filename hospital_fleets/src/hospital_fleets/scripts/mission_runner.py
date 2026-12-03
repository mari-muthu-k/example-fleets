#!/usr/bin/env python3
"""Autonomous mission loop for one hospital service cart.

Reads a mission file (config/missions/<robot>.yaml), then drives a route of stations
with move_base, waiting out the dwell time at each stop. No cargo, no coordination:
the cart plans on its own.

Publishes (in the robot's namespace):
  mission/status  std_msgs/String  human-readable state, e.g. "[3/6] -> East corridor mouth"
  mission/goal    geometry_msgs/PoseStamped  every navigation goal just before it is sent (corridor_watch reads it;
                                             Nav2 has no goal topic like move_base's /goal)
  mission/ready   std_msgs/Bool    latched; only with ~use_start_gate: move_base is up, waiting for the gate
"""
import math

from rclpy.action import ActionClient
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty

from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
import threading
from rclpy.executors import MultiThreadedExecutor
from rclpy.wait_for_message import wait_for_message as _doctor_ros_rclpy_wait_for_message


class _DoctorRosServiceException(Exception):
    """A service call failed (replaces ROS 1 ServiceException)."""


def _doctor_ros_call_service(client, request):
    """ROS 1 ServiceProxy call: block for the response, raise _DoctorRosServiceException on failure."""
    if not client.service_is_ready():
        raise _DoctorRosServiceException("service %s is not available" % client.srv_name)
    try:
        response = client.call(request)
    except Exception as error:
        raise _DoctorRosServiceException(str(error)) from error
    if response is None:
        raise _DoctorRosServiceException("service %s returned no response" % client.srv_name)
    return response


def _doctor_ros_message(msg_type, *args):
    """ROS 1 publish(*args): a message instance is used as is, other values fill the fields in order."""
    if len(args) == 1 and isinstance(args[0], msg_type):
        return args[0]
    return msg_type(**dict(zip(msg_type.get_fields_and_field_types(), args)))


def _doctor_ros_seconds(value):
    """Seconds as a float from a number or an rclpy Duration."""
    nanoseconds = getattr(value, "nanoseconds", None)
    return nanoseconds / 1e9 if nanoseconds is not None else float(value)


class _DoctorRosMoveBaseClient:
    """The ROS 1 move_base SimpleActionClient behaviour on a Nav2 NavigateToPose ActionClient.

    Keeps the timeouts and outcomes of the original: wait_for_result(timeout)
    returns False on timeout (measured on the node clock), get_state() is
    compared with GoalStatus.STATUS_SUCCEEDED, cancel_goal() cancels.
    """

    def __init__(self, node, action_name="navigate_to_pose"):
        self._node = node
        self._client = ActionClient(node, NavigateToPose, action_name)
        self._generation = 0
        self._done = None
        self._handle = None
        self._result = None
        self._rejected = False
        self._cancel_requested = False

    def wait_for_server(self, timeout=None):
        seconds = None if timeout is None else _doctor_ros_seconds(timeout)
        if seconds is not None and seconds <= 0:
            seconds = None  # a zero ROS 1 Duration means wait forever
        return self._client.wait_for_server(timeout_sec=seconds)

    def send_goal(self, goal):
        self._generation += 1
        generation = self._generation
        self._done = threading.Event()
        self._handle = None
        self._result = None
        self._rejected = False
        self._cancel_requested = False
        future = self._client.send_goal_async(goal)
        future.add_done_callback(lambda done: self._on_goal_response(generation, done))

    def _on_goal_response(self, generation, future):
        if generation != self._generation:
            return
        try:
            handle = future.result()
        except Exception:
            self._rejected = True
            self._done.set()
            return
        if not handle.accepted:
            self._rejected = True
            self._done.set()
            return
        self._handle = handle
        if self._cancel_requested:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda done: self._on_result(generation, done))

    def _on_result(self, generation, future):
        if generation != self._generation:
            return
        try:
            self._result = future.result()
        except Exception:
            self._rejected = True
        self._done.set()

    def wait_for_result(self, timeout=None):
        done = self._done
        if done is None:
            return False
        clock = self._node.get_clock()
        seconds = None if timeout is None else _doctor_ros_seconds(timeout)
        deadline = None
        if seconds is not None and seconds > 0:
            deadline = clock.now() + Duration(seconds=seconds)
        while rclpy.ok() and not done.is_set():
            if deadline is not None and clock.now() >= deadline:
                return False
            done.wait(0.05)
        return done.is_set()

    def get_state(self):
        if self._result is not None:
            return self._result.status
        if self._rejected:
            return GoalStatus.STATUS_ABORTED
        if self._handle is not None:
            return self._handle.status
        return GoalStatus.STATUS_UNKNOWN

    def get_goal_status_text(self):
        if self._result is not None:
            text = getattr(self._result.result, "error_msg", "")
            if text:
                return text
            names = {
                GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                GoalStatus.STATUS_ABORTED: "ABORTED",
                GoalStatus.STATUS_CANCELED: "CANCELED",
            }
            return names.get(self._result.status, "")
        if self._rejected:
            return "goal rejected"
        return ""

    def cancel_goal(self):
        if self._handle is not None:
            self._handle.cancel_goal_async()
        else:
            self._cancel_requested = True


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


def _doctor_ros_wait_for_message(node, topic, msg_type, timeout=None):
    """ROS 1 wait_for_message: return the next message, raise TimeoutError after ``timeout`` seconds.

    The node is already spun by a background executor, so rclpy's wait_for_message would race
    that executor for the message. Use a normal subscription callback instead, TRANSIENT_LOCAL
    so a latched message published before we subscribed is still delivered.
    """
    seconds = None if timeout is None else _doctor_ros_seconds(timeout)
    got = threading.Event()
    box = []

    def _cb(msg):
        if not box:
            box.append(msg)
            got.set()

    sub = node.create_subscription(msg_type, topic, _cb, QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    try:
        waited = 0.0
        while rclpy.ok() and not got.wait(0.1):
            waited += 0.1
            if seconds is not None and seconds > 0 and waited >= seconds:
                break
    finally:
        node.destroy_subscription(sub)
    if not box:
        raise TimeoutError("timed out waiting for a message on %s" % topic)
    return box[0]



class MissionRunner(Node):
    def __init__(self):
        super().__init__('mission_runner')
        _doctor_ros_spin_in_background(self)
        with open(self.declare_parameter('mission_file').value) as f:
            self.cfg = yaml.safe_load(f)
        self.robot = self.get_namespace().strip("/")
        self.stations = self.cfg["stations"]
        self.route = self.cfg["route"]
        self.loop = self.cfg.get("loop", True)
        self.goal_timeout = float(self.cfg.get("goal_timeout", 240))
        self.retries = int(self.cfg.get("retries", 2))
        self._validate()

        self.status_pub = self.create_publisher(String, "mission/status", QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))

        self.goal_pub = self.create_publisher(PoseStamped, "mission/goal", QoSProfile(depth=10))

        self.use_start_gate = self.declare_parameter('use_start_gate', False).value
        if self.use_start_gate:
            self.ready_pub = self.create_publisher(Bool, "mission/ready", QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))

        self.client = _DoctorRosMoveBaseClient(self)
        self.clear_costmaps = self.create_client(Empty, "move_base/clear_costmaps")
        self.cmd_vel = self.create_publisher(Twist, "cmd_vel", QoSProfile(depth=1))
        self.backoff_dist = float(self.cfg.get("backoff_distance", 0.3))

    def _validate(self):
        for step in self.route:
            if step["station"] not in self.stations:
                raise ValueError("route uses unknown station '%s'" % step["station"])

    # ------------------------------------------------------------------
    def status(self, text):
        self.get_logger().info("[%s] %s" % (self.cfg["mission"], text))
        self.status_pub.publish(_doctor_ros_message(String, text))

    def back_off(self):
        """Creep backwards to escape a wedge (e.g. a cart corner touching a wall).
        move_base cannot do this itself: once the footprint touches an obstacle every
        trajectory is in collision, so the DWA planner and rotate-recovery both fail."""
        speed = 0.08
        end = self.get_clock().now() + Duration(seconds=self.backoff_dist / speed)
        cmd = Twist()
        cmd.linear.x = -speed
        rate = _DoctorRosRate(self, 10)
        while self.get_clock().now() < end and rclpy.ok():
            self.cmd_vel.publish(cmd)
            rate.sleep()
        self.cmd_vel.publish(Twist())

    def goto(self, station):
        s = self.stations[station]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = s["x"]
        goal.pose.pose.position.y = s["y"]
        yaw = math.radians(s.get("yaw", 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        for attempt in range(1 + self.retries):
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            self.goal_pub.publish(goal.pose)
            self.client.send_goal(goal)
            done = self.client.wait_for_result(Duration(seconds=self.goal_timeout))
            if done and self.client.get_state() == GoalStatus.STATUS_SUCCEEDED:
                return True
            if (not rclpy.ok()):  # container stopping mid-leg: not a navigation failure
                return False
            if not done:
                self.client.cancel_goal()
            reason = "timeout" if not done else self.client.get_goal_status_text() or "aborted"
            self.get_logger().warning("%s: attempt %d to reach '%s' failed (%s); backing off and clearing costmaps" % (self.cfg["mission"], attempt + 1, station, reason))
            self.back_off()
            try:
                _doctor_ros_call_service(self.clear_costmaps, Empty.Request())
            except _DoctorRosServiceException:
                pass
            self.get_clock().sleep_for(Duration(seconds=3.0))
        return False

    # ------------------------------------------------------------------
    def _wait_for_nav2_active(self):
        """ROS 1 move_base only offered its action once it could take goals. Nav2 offers
        navigate_to_pose before its lifecycle manager activates it, and rejects goals until then,
        so also wait for bt_navigator to be ACTIVE."""
        from lifecycle_msgs.msg import State
        from lifecycle_msgs.srv import GetState
        client = self.create_client(GetState, "bt_navigator/get_state")
        try:
            while rclpy.ok():
                if client.wait_for_service(timeout_sec=1.0):
                    future = client.call_async(GetState.Request())
                    done = threading.Event()
                    future.add_done_callback(lambda _f: done.set())
                    done.wait(5.0)
                    result = future.result() if future.done() else None
                    if result is not None and result.current_state.id == State.PRIMARY_STATE_ACTIVE:
                        return
                threading.Event().wait(1.0)
        finally:
            self.destroy_client(client)

    def run(self):
        self.status("waiting for move_base")
        self.client.wait_for_server()
        self._wait_for_nav2_active()
        if self.use_start_gate:
            self.ready_pub.publish(_doctor_ros_message(Bool, True))
            self.status("ready, waiting for /start_gate/go")
            _doctor_ros_wait_for_message(self, "/start_gate/go", Bool)  # latched; raises on shutdown
        self.get_clock().sleep_for(Duration(seconds=float(self.cfg.get("start_delay", 0))))

        cycle = 0
        while rclpy.ok():
            cycle += 1
            self.status("cycle %d started" % cycle)
            for i, step in enumerate(self.route, 1):
                if (not rclpy.ok()):
                    return
                prefix = "[%d/%d]" % (i, len(self.route))
                name = self.stations[step["station"]].get("label", step["station"])
                self.status("%s -> %s" % (prefix, name))
                if not self.goto(step["station"]):
                    if (not rclpy.ok()):
                        return
                    self.status("%s could not reach %s, skipping" % (prefix, name))
                    continue
                self.status("%s @ %s" % (prefix, name))
                self.get_clock().sleep_for(Duration(seconds=float(step.get("dwell", 5))))
            self.status("cycle %d complete" % cycle)
            if not self.loop:
                return
            self.get_clock().sleep_for(Duration(seconds=float(self.cfg.get("cycle_pause", 10))))


if __name__ == "__main__":
    rclpy.init()
    try:
        MissionRunner().run()
    except ExternalShutdownException:
        pass  # container stopping: exit quietly
