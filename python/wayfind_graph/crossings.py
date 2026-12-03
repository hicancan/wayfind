"""Opt-in authored crossings between opposite carriageways."""
import math

from shapely.geometry import LineString, Point, mapping, shape
from shapely.ops import nearest_points, transform


def pedestrian_crossing(left, right, anchor, *, identifier, to_metric, from_metric,
                        barriers=(), max_width_m=22.0, min_width_m=1.5):
    """Join two mapped lanes near a supplied crossing location.

    Returns a walk-only feature or None if the lanes are not locally parallel,
    the gap is not a plausible transverse crossing, or a barrier blocks it.
    Does not infer crossing locations from road proximity.
    """
    def line(value):
        value = value if hasattr(value, 'geom_type') else shape(value)
        if value.geom_type != 'LineString':
            raise ValueError('carriageway must be a LineString')
        return transform(to_metric, value)

    lanes = (line(left), line(right))
    position = Point(to_metric(*anchor))
    a, b = [nearest_points(position, lane)[1] for lane in lanes]
    width = a.distance(b)
    if not min_width_m <= width <= max_width_m or max(position.distance(a), position.distance(b)) > max_width_m:
        return None

    def unit(x, y):
        length = math.hypot(x, y)
        return (x / length, y / length) if length > 1e-8 else (0.0, 0.0)

    def heading(lane, at):
        d = lane.project(at)
        before, after = lane.interpolate(max(0, d - 2)), lane.interpolate(min(lane.length, d + 2))
        return unit(after.x - before.x, after.y - before.y)

    directions = [heading(lane, endpoint) for lane, endpoint in zip(lanes, (a, b))]
    cross = unit(b.x - a.x, b.y - a.y)
    dot = lambda u, v: sum(x * y for x, y in zip(u, v))
    if abs(dot(*directions)) < 0.86 or any(abs(dot(d, cross)) > 0.5 for d in directions):
        return None
    path = LineString((a, b))
    for obstacle in barriers:
        obstacle = obstacle if hasattr(obstacle, 'geom_type') else shape(obstacle)
        if path.intersects(transform(to_metric, obstacle)):
            return None
    return {'type': 'Feature', 'geometry': mapping(transform(from_metric, path)),
            'properties': {'id': identifier, 'kind': 'crossing', 'walk': True, 'bike': False}}
