"""Convex patrol fence, including segment checks between sparse path samples."""
import math


def inside(point, polygon, margin=0.0):
    x, y = point
    if not all(math.isfinite(v) for v in (x, y)):
        return False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        # Configuration requires a counterclockwise, convex polygon.
        if dx * (y - a[1]) - dy * (x - a[0]) < margin * math.hypot(dx, dy) - 1e-9:
            return False
    return True


def path_inside(points, polygon, margin=0.0):
    # A convex set contains every segment joining two contained vertices.
    return bool(points) and all(inside(p, polygon, margin) for p in points)
