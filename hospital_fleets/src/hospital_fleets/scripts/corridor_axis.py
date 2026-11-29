"""Corridor geometry along the west->east station axis. Pure module: no ROS imports."""
import math

LATERAL_SLACK = 0.3  # m added to width/2 for the "inside" band


class CorridorAxis:
    """progress() increases toward the east station.

    The stations lie outside the corridor mouths; the corridor (config.length)
    is centred between them, so the west mouth is at progress
    (station_distance - length) / 2 and the east mouth at west mouth + length.
    """

    def __init__(self, config):
        dx = config.east.x - config.west.x
        dy = config.east.y - config.west.y
        self.station_distance = math.hypot(dx, dy)
        if self.station_distance <= 0:
            raise ValueError("corridor stations coincide")
        self.ux = dx / self.station_distance
        self.uy = dy / self.station_distance
        self.west_x = config.west.x
        self.west_y = config.west.y
        self.length = config.length
        self.half_band = config.width / 2.0 + LATERAL_SLACK
        self.mouth_west = (self.station_distance - self.length) / 2.0
        self.mouth_east = self.mouth_west + self.length

    def progress(self, x, y):
        return (x - self.west_x) * self.ux + (y - self.west_y) * self.uy

    def lateral(self, x, y):
        return abs(-(x - self.west_x) * self.uy + (y - self.west_y) * self.ux)

    def inside_corridor(self, x, y):
        p = self.progress(x, y)
        return (self.mouth_west <= p <= self.mouth_east
                and self.lateral(x, y) <= self.half_band)

    def distance_to_mouth(self, x, y):
        """Along-axis distance outside the corridor mouths (0 if between them)."""
        p = self.progress(x, y)
        if p < self.mouth_west:
            return self.mouth_west - p
        if p > self.mouth_east:
            return p - self.mouth_east
        return 0.0
