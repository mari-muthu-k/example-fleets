#!/usr/bin/env python3
"""Check that the Corridor is the only west-east route on the generated map.

Loads maps/hospital.yaml and the PGM it names (resolution and origin come from the yaml),
then flood-fills the free cells from a point in the west main corridor (-5.0, -14.6) to
a point in the east main corridor (5.0, -14.6):

1. With the Corridor plugged (a temporary filled rectangle x -3.5..3.5, y -16.15..-13.0),
   west and east must be disconnected at both 0.3 m (cart) and 0.1 m inflation.
2. With the Corridor open, west and east must be connected at 0.3 m inflation.

Cells darker than 100 are occupied. Unknown cells (205) count as free, which is the
conservative choice here: an unseen gap could only add routes, never remove them.
Occupied cells are inflated by a disk of the given radius.

Pure Python, no ROS: needs numpy and scipy (scipy.ndimage). Run it on the host or in
the image after build_map:

    python3 scripts/check_only_route.py [path/to/hospital.yaml]

Exits 0 when both checks pass, 1 when a check fails, 2 when the map cannot be loaded.
"""
import os
import sys

import numpy as np
from scipy import ndimage

WEST = (-5.0, -14.6)
EAST = (5.0, -14.6)
PLUG = (-3.5, 3.5, -16.15, -13.0)  # x_min, x_max, y_min, y_max
OCCUPIED_BELOW = 100
INFLATIONS = (0.3, 0.1)  # metres; the first one is the cart inflation


def load_yaml(path):
    """Read the few flat keys map_server uses (no PyYAML needed)."""
    meta = {}
    with open(path) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if ":" not in line:
                continue
            key, val = (s.strip() for s in line.split(":", 1))
            meta[key] = val
    try:
        image = meta["image"]
        res = float(meta["resolution"])
        origin = [float(v) for v in meta["origin"].strip("[]").split(",")]
    except (KeyError, ValueError) as e:
        raise ValueError("%s: missing or bad image/resolution/origin (%s)" % (path, e))
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    return image, res, origin[0], origin[1]


def load_pgm(path):
    """Read a binary (P5) 8-bit PGM. Row 0 is the top of the map (max y)."""
    with open(path, "rb") as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    pos += 1  # single whitespace after maxval
    if tokens[0] != b"P5" or int(tokens[3]) > 255:
        raise ValueError("%s: only 8-bit binary PGM (P5) is supported" % path)
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(data, np.uint8, w * h, pos).reshape(h, w)
    return img


class Grid:
    def __init__(self, img, res, ox, oy):
        self.img, self.res, self.ox, self.oy = img, res, ox, oy
        self.h, self.w = img.shape

    def cell(self, x, y):
        """World (x, y) -> (row, col) in the image array."""
        col = int(np.floor((x - self.ox) / self.res))
        row = self.h - 1 - int(np.floor((y - self.oy) / self.res))
        if not (0 <= row < self.h and 0 <= col < self.w):
            raise ValueError("point (%g, %g) is outside the map" % (x, y))
        return row, col

    def rect(self, x0, x1, y0, y1):
        """Row/col slices covering the world rectangle (clipped to the map)."""
        c0 = max(int(np.floor((x0 - self.ox) / self.res)), 0)
        c1 = min(int(np.ceil((x1 - self.ox) / self.res)), self.w)
        r_top = self.h - int(np.ceil((y1 - self.oy) / self.res))
        r_bot = self.h - int(np.floor((y0 - self.oy) / self.res))
        return slice(max(r_top, 0), min(r_bot, self.h)), slice(c0, c1)


def disk(radius_cells):
    r = int(np.ceil(radius_cells))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    return xx * xx + yy * yy <= radius_cells * radius_cells


def connected(grid, occupied, inflation):
    """True if WEST and EAST are in the same free region after inflating `occupied`."""
    blocked = ndimage.binary_dilation(occupied, structure=disk(inflation / grid.res))
    labels, _ = ndimage.label(~blocked)  # 4-connected flood fill
    lw, le = labels[grid.cell(*WEST)], labels[grid.cell(*EAST)]
    for name, pt, lab in (("west", WEST, lw), ("east", EAST, le)):
        if lab == 0:
            raise RuntimeError("%s point %s is blocked at %.2f m inflation" % (name, pt, inflation))
    return lw == le


def main(argv):
    here = os.path.dirname(os.path.abspath(__file__))
    yaml_path = argv[1] if len(argv) > 1 else os.path.join(here, "..", "maps", "hospital.yaml")
    try:
        image, res, ox, oy = load_yaml(yaml_path)
        grid = Grid(load_pgm(image), res, ox, oy)
        grid.cell(*WEST), grid.cell(*EAST)
    except (OSError, ValueError) as e:
        print("check_only_route: cannot load map: %s" % e)
        return 2

    occupied = grid.img < OCCUPIED_BELOW  # unknown (205) stays free
    plugged = occupied.copy()
    plugged[grid.rect(*PLUG)] = True

    failures = []
    try:
        for inf in INFLATIONS:
            if connected(grid, plugged, inf):
                failures.append("west and east are connected at %.2f m inflation with the "
                                "Corridor plugged: another route exists" % inf)
            else:
                print("ok: corridor plugged, west/east disconnected at %.2f m inflation" % inf)
        if connected(grid, occupied, INFLATIONS[0]):
            print("ok: corridor open, west/east connected at %.2f m inflation" % INFLATIONS[0])
        else:
            failures.append("west and east are not connected at %.2f m inflation with the "
                            "Corridor open: the Corridor is not passable" % INFLATIONS[0])
    except (RuntimeError, ValueError) as e:
        failures.append(str(e))

    for f in failures:
        print("FAIL: %s" % f)
    if failures:
        return 1
    print("check_only_route: the Corridor is the only west-east route (%s)" % yaml_path)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
