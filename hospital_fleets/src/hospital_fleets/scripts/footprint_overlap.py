"""Oriented-rectangle overlap (separating axis theorem). Pure module: no ROS imports."""
import math

EPS = 1e-9


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _corners(pose, size):
    x, y, yaw = pose
    hl, hw = size[0] / 2.0, size[1] / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


def overlap(pose_a, size_a, pose_b, size_b):
    """pose=(x, y, yaw), size=(length, width). Touching edges are not overlap."""
    ca, cb = _corners(pose_a, size_a), _corners(pose_b, size_b)
    for yaw in (pose_a[2], pose_a[2] + math.pi / 2, pose_b[2], pose_b[2] + math.pi / 2):
        ax, ay = math.cos(yaw), math.sin(yaw)
        pa = [px * ax + py * ay for px, py in ca]
        pb = [px * ax + py * ay for px, py in cb]
        # Separated (or merely touching) on this axis -> no overlap.
        if min(pa) >= max(pb) - EPS or min(pb) >= max(pa) - EPS:
            return False
    return True
