"""Load and validate corridor_config.yaml. Pure module: no ROS imports, no defaults."""
import math
from dataclasses import dataclass

import yaml


class ConfigError(Exception):
    def __init__(self, field, reason):
        self.field = field
        self.reason = reason
        super().__init__("corridor_config: %s: %s" % (field, reason))


@dataclass
class Station:
    x: float
    y: float
    yaw: float


@dataclass
class CorridorConfig:
    width: float
    length: float
    capacity: int
    west: Station
    east: Station

    @staticmethod
    def load(path):
        try:
            with open(path) as f:
                data = yaml.safe_load(f)
        except (OSError, yaml.YAMLError) as e:
            raise ConfigError(str(path), "cannot read file: %s" % e)
        return CorridorConfig.from_dict(data)

    @staticmethod
    def from_dict(data):
        corridor = _section(data, "corridor")
        stations = _section(data, "stations")
        width = _number(corridor, "corridor.width", "width")
        length = _number(corridor, "corridor.length", "length")
        if not 0 < width <= 10.0:
            raise ConfigError("corridor.width", "must be in (0, 10], got %r" % width)
        if not 0 < length <= 200.0:
            raise ConfigError("corridor.length", "must be in (0, 200], got %r" % length)
        if "capacity" not in corridor:
            raise ConfigError("corridor.capacity", "missing")
        cap = corridor["capacity"]
        if isinstance(cap, bool) or not isinstance(cap, (int, float)) or cap != 1:
            raise ConfigError("corridor.capacity", "must be exactly 1, got %r" % (cap,))
        return CorridorConfig(width, length, 1,
                              _station(stations, "corridor_west"),
                              _station(stations, "corridor_east"))


def _section(data, key):
    if not isinstance(data, dict) or key not in data:
        raise ConfigError(key, "missing")
    if not isinstance(data[key], dict):
        raise ConfigError(key, "must be a mapping")
    return data[key]


def _number(d, field, key):
    if key not in d:
        raise ConfigError(field, "missing")
    v = d[key]
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ConfigError(field, "must be a number, got %r" % (v,))
    if not math.isfinite(v):
        raise ConfigError(field, "must be finite, got %r" % (v,))
    return float(v)


def _station(stations, name):
    if name not in stations:
        raise ConfigError("stations." + name, "missing")
    s = stations[name]
    if not isinstance(s, dict):
        raise ConfigError("stations." + name, "must be a mapping with x, y, yaw")
    return Station(*(_number(s, "stations.%s.%s" % (name, k), k) for k in ("x", "y", "yaw")))
