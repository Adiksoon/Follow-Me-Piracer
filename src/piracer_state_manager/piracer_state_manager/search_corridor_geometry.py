"""Conservative planar footprint bounds for the physical SEARCH trial."""

import math
from functools import lru_cache

from piracer_search.observation_goal import PATH_PADDED, _cells_under_footprint


LOOKAHEAD_M = 0.60
LEFT_CURVATURE = 1.0579588
RIGHT_CURVATURE = -1.1568418
_EPS = 1e-10
_ARC_STEP_M = .10
_RADIUS_M = max(math.hypot(x, y) for x, y in PATH_PADDED)


def _rotated_support(along, across, max_angle):
    """Maximize along*cos(angle) + across*sin(angle) in [0, max_angle]."""
    angle = min(max_angle, math.atan2(across, along))
    return along * math.cos(angle) + across * math.sin(angle)


def swept_bounds(distance):
    """Bound every footprint along forward travel of up to distance meters.

    With arc length s, yaw lies in [RIGHT_CURVATURE*s, LEFT_CURVATURE*s],
    even when curvature changes in mid-arc. Integrating the corresponding
    sine bounds gives lateral displacement. For the rear bound, integrating
    cos(k*s) gives sin(k*s)/k, more than the footprint's lateral overhang
    times sin(k*s). The rear edge can therefore never precede its initial x.
    """
    rear = -min(x for x, _ in PATH_PADDED)
    nose = max(x for x, _ in PATH_PADDED)
    half_width = max(abs(y) for _, y in PATH_PADDED)
    left, right = LEFT_CURVATURE, -RIGHT_CURVATURE
    max_turn = max(left, right)
    if not 0 <= max_turn * distance <= math.pi / 2 or max_turn * half_width > 1:
        raise ValueError("Swept bounds require forward motion within a quarter turn")
    left_angle, right_angle = left * distance, right * distance

    def side_extent(turn, angle, other_angle):
        displacement = 2 * math.sin(angle / 2) ** 2 / turn
        return displacement + max(
            _rotated_support(half_width, nose, angle),
            _rotated_support(half_width, rear, other_angle),
        )

    front = distance + _rotated_support(nose, half_width, max(left_angle, right_angle))
    return -rear, front, -side_extent(right, right_angle, left_angle), side_extent(
        left, left_angle, right_angle
    )


def rectangle(bounds):
    x_min, x_max, y_min, y_max = bounds
    return ((x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max))


def map_obstacles(geometry, data, pose, footprint):
    """Count checked, unknown and occupied cells, or None outside the grid."""
    cells = _cells_under_footprint(*geometry, pose[:2], pose[2], footprint)
    if cells is None:
        return None
    width = geometry[0]
    unknown = occupied = 0
    for column, row in cells:
        value = data[row * width + column]
        unknown += value < 0
        occupied += value > 0
    return len(cells), unknown, occupied


def _convex_hull(points):
    def half(points):
        edge = []
        for x, y in points:
            while len(edge) > 1:
                ax, ay = edge[-2]
                bx, by = edge[-1]
                if (bx - ax) * (y - ay) - (by - ay) * (x - ax) > 0:
                    break
                edge.pop()
            edge.append((x, y))
        return edge

    ordered = sorted(set(points))
    return tuple(half(ordered)[:-1] + half(reversed(ordered))[:-1])


def _arc_corners(curvature, distance):
    yaw = curvature * distance
    c, s = math.cos(yaw), math.sin(yaw)
    x = distance * s / yaw if yaw else distance
    y = 2 * math.sin(yaw / 2) ** 2 / curvature if yaw else 0.
    return tuple((x + c * px - s * py, y + s * px + c * py) for px, py in PATH_PADDED)


@lru_cache(maxsize=64)
def sweep_pieces(curvature, prefix_distance, arc_distance):
    """Enclose an uncertain short prefix followed by the one admitted curvature.

    The prefix can retain or change any prior forward steering. Its center
    displacement follows the integral of the sine of its bounded heading.
    Over each fixed-curvature arc segment, hull sample corners and add both
    interpolation error bounds. This covers motion between all samples.
    """
    left_yaw = LEFT_CURVATURE * prefix_distance
    right_yaw = RIGHT_CURVATURE * prefix_distance
    left_y = 2 * math.sin(left_yaw / 2) ** 2 / LEFT_CURVATURE
    right_y = 2 * math.sin(right_yaw / 2) ** 2 / RIGHT_CURVATURE
    offsets = rectangle((0., prefix_distance, right_y, left_y))
    half_yaw_span = (left_yaw - right_yaw) / 2
    headings = (right_yaw, right_yaw + half_yaw_span, left_yaw)
    rotations = tuple((math.cos(yaw), math.sin(yaw)) for yaw in headings)
    count = max(1, math.ceil(arc_distance / _ARC_STEP_M))
    step = arc_distance / count
    arc_slack = abs(curvature) * (1 + abs(curvature) * _RADIUS_M) * step ** 2 / 8
    left_corners = _arc_corners(curvature, 0.)
    pieces = []
    for index in range(1, count + 1):
        distance = index * step
        right_corners = _arc_corners(curvature, distance)
        corners = _convex_hull((c*x-s*y, s*x+c*y)
                               for x, y in left_corners + right_corners
                               for c, s in rotations)
        hull = _convex_hull((x + dx, y + dy) for x, y in corners for dx, dy in offsets)
        yaw_slack = (distance + _RADIUS_M) * half_yaw_span ** 2 / 8
        pieces.append((hull, arc_slack + yaw_slack + _EPS))
        left_corners = right_corners
    return tuple(pieces)


def _projection_bounds(polygon, axes, pad, cell_half_size):
    for ax, ay in axes:
        projections = [ax*x + ay*y for x, y in polygon]
        slack = pad * math.hypot(ax, ay) + cell_half_size * (abs(ax) + abs(ay)) + _EPS
        yield ax, ay, min(projections) - slack, max(projections) + slack


def _edge_normals(polygon):
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        yield ay - by, bx - ax


def _raster_piece(polygon, pad, width, height):
    # A pad disk is bounded by its support along the polygon and grid normals.
    x_min, x_max = min(x for x, _ in polygon) - pad, max(x for x, _ in polygon) + pad
    y_min, y_max = min(y for _, y in polygon) - pad, max(y for _, y in polygon) + pad
    if min(x_min, y_min) < -_EPS or x_max > width + _EPS or y_max > height + _EPS:
        return None
    min_row = max(0, math.ceil(y_min - 1 - _EPS))
    max_row = min(height - 1, math.floor(y_max + _EPS))
    axes = tuple(_projection_bounds(polygon, _edge_normals(polygon), pad, .5))
    cells = set()
    for row in range(min_row, max_row + 1):
        y = row + .5
        left, right = x_min - .5 - _EPS, x_max + .5 + _EPS
        for ax, ay, low, high in axes:
            offset = ay * y
            if ax > 0:
                left, right = max(left, (low - offset) / ax), min(right, (high - offset) / ax)
            elif ax < 0:
                left, right = max(left, (high - offset) / ax), min(right, (low - offset) / ax)
            elif not low <= offset <= high:
                left, right = 1., 0.
                break
        base = row * width
        col_min = max(0, math.ceil(left - .5))
        col_max = min(width - 1, math.floor(right - .5))
        cells.update(range(base + col_min, base + col_max + 1))
    return cells


def sweep_map_obstacles(geometry, data, pose, pieces):
    """Return the occupied/unknown counts over the rasterized union of pieces."""
    width, height, res, (ox, oy, origin_yaw) = geometry
    x, y, yaw = pose
    dx, dy = x - ox, y - oy
    co, so = math.cos(origin_yaw), math.sin(origin_yaw)
    ux, uy = (co*dx + so*dy) / res, (-so*dx + co*dy) / res
    c, s = math.cos(yaw - origin_yaw) / res, math.sin(yaw - origin_yaw) / res
    indices = set()
    for hull, pad in pieces:
        polygon = tuple((ux + c*x - s*y, uy + s*x + c*y) for x, y in hull)
        cells = _raster_piece(polygon, pad / res, width, height)
        if cells is None:
            return None
        indices.update(cells)
    if not indices:
        return None
    unknown = occupied = 0
    for index in indices:
        value = data[index]
        unknown += value < 0
        occupied += value > 0
    return len(indices), unknown, occupied


@lru_cache(maxsize=64)
def _scan_planes(pieces):
    planes = []
    for hull, pad in pieces:
        axes = [(1., 0.), (0., 1.)]
        for ax, ay in _edge_normals(hull):
            norm = math.hypot(ax, ay)
            axes.append((ax / norm, ay / norm))
        planes.append(tuple(_projection_bounds(hull, axes, pad, 0.)))
    return tuple(planes)


def sweep_scan_hits(points, pieces):
    if not points:
        return 0
    planes = _scan_planes(pieces)
    return sum(any(all(low - slack <= ax*x + ay*y <= high + slack
                       for ax, ay, low, high in piece)
                   for piece in planes)
               for x, y, slack in points)
