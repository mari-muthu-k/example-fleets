#!/usr/bin/env python3
"""Build an occupancy map of the running Gazebo world from ground truth.

A static lidar probe (urdf/map_probe.sdf) is teleported over a grid of poses. Every beam
is ray-traced into a hit/miss grid, and the result is written as a map_server map
(PGM + YAML). Because the probe pose is exact, no SLAM is needed.

Run it with:  roslaunch hospital_fleets build_map.launch.xml
"""
import math
import os

import numpy as np
import rclpy
# TODO(doctor-ros): gazebo_msgs ModelState (gazebo_msgs.msg) has no mechanical ros_gz equivalent; keep the code and configure ros_gz_bridge service /world/<world>/set_pose (ros_gz_interfaces/srv/SetEntityPose, pose and entity name)
from gazebo_msgs.msg import ModelState
# TODO(doctor-ros): gazebo_msgs SetModelState (gazebo_msgs.srv) has no mechanical ros_gz equivalent; keep the code and configure ros_gz_bridge service /world/<world>/set_pose (ros_gz_interfaces/srv/SetEntityPose)
from gazebo_msgs.srv import SetModelState
from sensor_msgs.msg import LaserScan

from rclpy.duration import Duration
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


def _doctor_ros_seconds(value):
    """Seconds as a float from a number or an rclpy Duration."""
    nanoseconds = getattr(value, "nanoseconds", None)
    return nanoseconds / 1e9 if nanoseconds is not None else float(value)


def _doctor_ros_wait_for_message(node, topic, msg_type, timeout=None):
    """ROS 1 wait_for_message: return the next message, raise TimeoutError after ``timeout`` seconds."""
    seconds = -1.0 if timeout is None else _doctor_ros_seconds(timeout)
    received, message = _doctor_ros_rclpy_wait_for_message(msg_type, node, topic, time_to_wait=seconds)
    if not received:
        raise TimeoutError("timed out waiting for a message on %s" % topic)
    return message


def _doctor_ros_wait_for_service(node, service, timeout=None):
    """ROS 1 wait_for_service: return once ``service`` exists, raise TimeoutError after ``timeout`` seconds."""
    name = node.resolve_service_name(service)
    clock = node.get_clock()
    deadline = None
    if timeout is not None:
        deadline = clock.now() + Duration(seconds=_doctor_ros_seconds(timeout))
    event = threading.Event()
    while rclpy.ok():
        if any(name == known for known, _types in node.get_service_names_and_types()):
            return
        if deadline is not None and clock.now() >= deadline:
            raise TimeoutError("timed out waiting for service %s" % name)
        event.wait(0.1)


rclpy.init()
node = rclpy.create_node('build_map')
_doctor_ros_spin_in_background(node)
x_min, x_max = node.declare_parameter('x_min').value, node.declare_parameter('x_max').value
y_min, y_max = node.declare_parameter('y_min').value, node.declare_parameter('y_max').value
step = node.declare_parameter('step', 1.0).value
res = node.declare_parameter('resolution', 0.05).value
out = node.declare_parameter('output').value  # path without extension
model = node.declare_parameter('probe_model', "map_probe").value

w = int(math.ceil((x_max - x_min) / res))
h = int(math.ceil((y_max - y_min) / res))
hits = np.zeros((h, w), np.int32)
miss = np.zeros((h, w), np.int32)

# TODO(doctor-ros): gazebo_msgs topic or service /gazebo/set_model_state has no mechanical ros_gz equivalent; keep the code and configure ros_gz_bridge service /world/<world>/set_pose (ros_gz_interfaces/srv/SetEntityPose)
_doctor_ros_wait_for_service(node, "/gazebo/set_model_state")
# TODO(doctor-ros): gazebo_msgs topic or service /gazebo/set_model_state has no mechanical ros_gz equivalent; keep the code and configure ros_gz_bridge service /world/<world>/set_pose (ros_gz_interfaces/srv/SetEntityPose)
set_state = node.create_client(SetModelState, "/gazebo/set_model_state")


def to_cells(xs, ys):
    cx = ((xs - x_min) / res).astype(np.int64)
    cy = ((ys - y_min) / res).astype(np.int64)
    ok = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
    return cy[ok], cx[ok]


poses = [(x, y) for x in np.arange(x_min + step / 2, x_max, step)
         for y in np.arange(y_min + step / 2, y_max, step)]
used = 0
for i, (px, py) in enumerate(poses):
    s = ModelState(model_name=model, reference_frame="world")
    s.pose.position.x, s.pose.position.y = px, py
    s.pose.orientation.w = 1.0
    _doctor_ros_call_service(set_state, s)
    node.get_clock().sleep_for(Duration(seconds=0.15))
    # first scan after the move may still be from the old pose; take the second one
    _doctor_ros_wait_for_message(node, "/map_probe/scan", LaserScan, timeout=5)
    scan = _doctor_ros_wait_for_message(node, "/map_probe/scan", LaserScan, timeout=5)

    r = np.asarray(scan.ranges, np.float64)
    finite = np.isfinite(r) & (r >= scan.range_min)
    # Probe inside furniture/walls: most beams are tiny -> unreliable, skip this pose
    if np.count_nonzero(finite & (r < 0.25)) > 0.2 * len(r):
        continue
    used += 1
    ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    rr = np.where(finite, r, scan.range_max)

    # free space along every beam (stop just short of the hit)
    t = np.arange(0.0, scan.range_max, res * 0.8)
    for a, d in zip(ang, rr):
        tt = t[t < d - res]
        miss[to_cells(px + tt * math.cos(a), py + tt * math.sin(a))] += 1
    # obstacle at each real hit
    hx, hy = px + r[finite] * np.cos(ang[finite]), py + r[finite] * np.sin(ang[finite])
    np.add.at(hits, to_cells(hx, hy), 1)

    if i % 100 == 0:
        node.get_logger().info("build_map: %d/%d poses (%d usable)" % (i, len(poses), used))

occ = (hits >= 2) & (hits > 0.2 * miss)
free = (miss > 0) & ~occ
img = np.full((h, w), 205, np.uint8)  # unknown
img[free] = 254
img[occ] = 0
img = np.flipud(img)  # PGM row 0 is the top (max y)

os.makedirs(os.path.dirname(out), exist_ok=True)
with open(out + ".pgm", "wb") as f:
    f.write(b"P5\n%d %d\n255\n" % (w, h))
    f.write(img.tobytes())
with open(out + ".yaml", "w") as f:
    f.write("# Generated by scripts/build_map.py from Gazebo ground truth (lidar height 0.2 m)\n")
    f.write("image: %s.pgm\nresolution: %g\norigin: [%g, %g, 0.0]\n" % (os.path.basename(out), res, x_min, y_min))
    f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
node.get_logger().info("build_map: wrote %s.{pgm,yaml} (%dx%d, %d usable poses)" % (out, w, h, used))
