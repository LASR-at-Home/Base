"""Which detections count: on the table (inside its polygon, map frame) and confident enough.

Config (read every time, so `ros2 param set` works live):
    pick_and_place.table.polygon         x1, y1, x2, y2, ... the table's corners/legs in the map frame
                                         (any order). Fewer than 3 points or all zeros: no table filter.
    pick_and_place.table.polygon_margin  metres added on every side (the top overhangs the legs)
    pick_and_place.min_confidence        detections below this are ignored (and never drawn)
    pick_and_place.table.height          table top height (m); an object with no depth reading is
                                         placed where its box bottom meets this height
"""
import math

MARGIN = 0.15
MIN_CONF = 0.55
HEIGHT = 0.75   # m, table top above the floor (used when an object has no depth reading)


def _param(node, name, default):
    try:
        v = node.get_parameter(name).value
        return default if v is None else v
    except Exception:
        return default


def min_confidence(node):
    return float(_param(node, "pick_and_place.min_confidence", MIN_CONF))


def table_height(node):
    return float(_param(node, "pick_and_place.table.height", HEIGHT))


def _order_round(pts):
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    return sorted(pts, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))   # anticlockwise


def _grow(poly, d):
    """Push every side of an anticlockwise convex polygon out by d metres."""
    n, sides = len(poly), []
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy) or 1e-9
        sides.append(((x1 + dy / length * d, y1 - dx / length * d), (dx, dy)))
    out = []
    for i in range(n):
        (p, r), (q, s) = sides[i - 1], sides[i]
        den = r[0] * s[1] - r[1] * s[0]
        if abs(den) < 1e-12:
            out.append(q)
            continue
        t = ((q[0] - p[0]) * s[1] - (q[1] - p[1]) * s[0]) / den
        out.append((p[0] + t * r[0], p[1] + t * r[1]))
    return out


def table_polygon(node):
    """The table area (anticlockwise, map frame), margin included, or None if not configured."""
    flat = list(_param(node, "pick_and_place.table.polygon", []) or [])
    pts = [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat) - 1, 2)]
    if len(pts) < 3 or all(x == 0 and y == 0 for x, y in pts):
        return None
    return _grow(_order_round(pts), float(_param(node, "pick_and_place.table.polygon_margin", MARGIN)))


def inside(poly, x, y):
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1) < 0:
            return False
    return True
