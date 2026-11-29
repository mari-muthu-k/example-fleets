#!/usr/bin/env python3
"""Start-up check: mission files' corridor stations must match corridor_config.yaml.

Usage: check_stations.py corridor_config.yaml mission.yaml [mission.yaml ...]
Run by the corridor-watch compose command before roslaunch; a non-zero exit blocks startup.

Mission files give yaw in degrees (mission_runner.py applies math.radians);
corridor_config.yaml gives yaw in radians.
"""
import math
import os
import sys

import yaml

# Run via catkin's devel wrapper, sys.path[0] is devel/lib; import the modules next to this file.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from corridor_config import ConfigError, CorridorConfig

STATIONS = ("corridor_west", "corridor_east")


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stations_match(a, b, pos_tol=0.01, yaw_tol=0.01):
    """a, b: objects with x, y, yaw (radians)."""
    return (math.hypot(a.x - b.x, a.y - b.y) <= pos_tol
            and abs(_wrap(a.yaw - b.yaw)) <= yaw_tol)


def _fmt(s):
    return "(x=%.3f, y=%.3f, yaw=%.4f rad)" % (s.x, s.y, s.yaw)


def _strip_ros_args(argv):
    """Drop ROS remappings (name:=value) and private args (__name:=..., __log:=...) that roslaunch appends."""
    return [a for a in argv if not a.startswith('__') and ':=' not in a]


def main(argv):
    argv = _strip_ros_args(argv)
    if len(argv) < 3:
        print("usage: check_stations.py corridor_config.yaml mission.yaml [...]", file=sys.stderr)
        return 1
    try:
        cfg = CorridorConfig.load(argv[1])
    except ConfigError as e:
        print(e, file=sys.stderr)
        return 1
    expected = {"corridor_west": cfg.west, "corridor_east": cfg.east}
    for path in argv[2:]:
        try:
            with open(path) as f:
                stations = (yaml.safe_load(f) or {}).get("stations") or {}
        except (OSError, yaml.YAMLError, AttributeError) as e:
            print("check_stations: cannot read %s: %s" % (path, e), file=sys.stderr)
            return 1
        for name in STATIONS:
            s = stations.get(name)
            try:
                got = type(cfg.west)(float(s["x"]), float(s["y"]),
                                     math.radians(float(s.get("yaw", 0.0))))
            except (TypeError, KeyError, ValueError, AttributeError):
                print("check_stations: MISMATCH %s in %s: missing or invalid (config %s)"
                      % (name, path, _fmt(expected[name])), file=sys.stderr)
                return 1
            if not stations_match(got, expected[name]):
                print("check_stations: MISMATCH %s in %s: mission %s != config %s"
                      % (name, path, _fmt(got), _fmt(expected[name])), file=sys.stderr)
                return 1
    print("check_stations: ok (%d mission file(s) match %s)" % (len(argv) - 2, argv[1]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
