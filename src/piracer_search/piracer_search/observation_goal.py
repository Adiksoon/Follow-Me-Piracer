"""Select frontier goals and observation poses from the upstream frontier geometry."""

import math


# CP28 P05T path-gate footprint with its sampling margin.
PATH_PADDED = ((-.053, -.1415), (.279, -.1415), (.279, .1415), (-.053, .1415))
_NOSE_M = max(x for x, _ in PATH_PADDED)
_MIN_DISTANCE_M = 0.20
_MAX_DISTANCE_M = 0.60
_STARTUP_HEADING_TOLERANCE = math.radians(5.0)
_CARDINAL = ((1, 0), (0, 1), (-1, 0), (0, -1))
_GEOMETRY_EPS = 1e-10
# Physical OAK-D Lite mount and observed 768 px RGB calibration.
_CAMERA_X_M = 0.159
_CAMERA_HALF_ANGLE = math.atan(380.0 / 598.631)
_MAX_FRONTIER_ALTERNATIVES = 4


def _finite_vector(values, size):
    return (
        isinstance(values, (tuple, list))
        and len(values) == size
        and all(
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(value)
            for value in values
        )
    )


def frontier_goal_points(candidate, robot_xy, resolution):
    """Try the centroid, then the near side and a spatially spread sample of the frontier."""
    centroid = candidate["pose_world"][:2]
    if not _finite_vector(centroid, 2):
        return
    centroid = tuple(centroid)
    yield centroid

    points = candidate.get("frontiers_world", ())
    if not isinstance(points, (tuple, list)) or not math.isfinite(resolution) or resolution <= 0.0:
        return
    remaining = {tuple(point) for point in points if _finite_vector(point, 2)}
    tested = [centroid]
    for index in range(_MAX_FRONTIER_ALTERNATIVES):
        remaining = {point for point in remaining if math.dist(point, tested[-1]) >= resolution * .99}
        if not remaining:
            return
        if index == 0:
            point = min(remaining, key=lambda xy: (math.dist(xy, robot_xy), xy))
        else:
            point = min(remaining, key=lambda xy: (-min(math.dist(xy, other) for other in tested),
                                                  math.dist(xy, robot_xy), xy))
        tested.append(point)
        yield point


def path_reaches_frontier(grid, path, goal_xy):
    """Reject truncated plans outside one map cell of the requested frontier goal."""
    if path.header.frame_id != grid.header.frame_id or len(path.poses) < 2:
        return False
    endpoint = path.poses[-1].pose.position
    return math.dist((endpoint.x, endpoint.y), goal_xy) <= grid.info.resolution


def _grid_geometry(grid):
    info = grid.info
    width, height, resolution = info.width, info.height, info.resolution
    origin = info.origin
    q = origin.orientation
    quaternion = (q.x, q.y, q.z, q.w)
    if (
        type(width) is not int or width <= 0
        or type(height) is not int or height <= 0
        or not _finite_vector((resolution, origin.position.x, origin.position.y), 3)
        or resolution <= 0
        or not _finite_vector(quaternion, 4)
        or abs(q.x) > 1e-6 or abs(q.y) > 1e-6
        or not math.isclose(sum(value * value for value in quaternion), 1.0, abs_tol=.001)
        or len(grid.data) != width * height
        or any(type(value) is not int or not -1 <= value <= 100 for value in grid.data)
    ):
        raise ValueError("Invalid observation map")
    yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    return width, height, resolution, (origin.position.x, origin.position.y, yaw)


def _cells_under_footprint(width, height, resolution, origin, pose, yaw, footprint):
    """Return map cells touched by the full rotated footprint, or None if out of map."""
    origin_x, origin_y, origin_yaw = origin
    pose_x, pose_y = pose
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    cos_origin, sin_origin = math.cos(origin_yaw), math.sin(origin_yaw)
    polygon = []
    for local_x, local_y in footprint:
        world_x = pose_x + cos_yaw * local_x - sin_yaw * local_y
        world_y = pose_y + sin_yaw * local_x + cos_yaw * local_y
        dx, dy = world_x - origin_x, world_y - origin_y
        map_x = (cos_origin * dx + sin_origin * dy) / resolution
        map_y = (-sin_origin * dx + cos_origin * dy) / resolution
        polygon.append((map_x, map_y))

    min_x = min(point[0] for point in polygon)
    max_x = max(point[0] for point in polygon)
    min_y = min(point[1] for point in polygon)
    max_y = max(point[1] for point in polygon)
    if (min_x < -_GEOMETRY_EPS or min_y < -_GEOMETRY_EPS
            or max_x > width + _GEOMETRY_EPS
            or max_y > height + _GEOMETRY_EPS):
        return None

    # Include boundary-touching cells conservatively. Clamp to map bounds because
    # a footprint that only touches the outer map edge is still inside the map.
    first_x = max(0, math.floor(min_x) - 1)
    last_x = min(width, math.ceil(max_x) + 1)
    first_y = max(0, math.floor(min_y) - 1)
    last_y = min(height, math.ceil(max_y) + 1)
    axes = [(1.0, 0.0), (0.0, 1.0)]
    for index, point in enumerate(polygon):
        next_point = polygon[(index + 1) % len(polygon)]
        edge_x = next_point[0] - point[0]
        edge_y = next_point[1] - point[1]
        axes.append((-edge_y, edge_x))

    touched = []
    for cell_y in range(first_y, last_y):
        for cell_x in range(first_x, last_x):
            square = (
                (cell_x, cell_y), (cell_x + 1, cell_y),
                (cell_x + 1, cell_y + 1), (cell_x, cell_y + 1),
            )
            separated = False
            for axis_x, axis_y in axes:
                polygon_projection = [
                    x * axis_x + y * axis_y for x, y in polygon
                ]
                square_projection = [
                    x * axis_x + y * axis_y for x, y in square
                ]
                if (max(polygon_projection) < min(square_projection) - _GEOMETRY_EPS
                        or max(square_projection)
                        < min(polygon_projection) - _GEOMETRY_EPS):
                    separated = True
                    break
            if not separated:
                touched.append((cell_x, cell_y))
    return touched or None


def _footprint_free(geometry, data, pose):
    width, height, resolution, origin = geometry
    touched = _cells_under_footprint(
        width, height, resolution, origin, pose[:2], pose[2], PATH_PADDED,
    )
    return touched is not None and all(data[row * width + col] == 0 for col, row in touched)


def footprint_is_free(grid, pose):
    """Check that the entire padded footprint occupies known-free grid cells."""
    try:
        return _finite_vector(pose, 3) and _footprint_free(_grid_geometry(grid), grid.data, pose)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return False


def _startup_standoff_pose(geometry, data, robot_pose, rays):
    width, height, resolution, _ = geometry
    first_distance = _MIN_DISTANCE_M + resolution / 2
    for ray_x, ray_y, yaw, frontier_distance in rays:
        last_distance = min(_MAX_DISTANCE_M, frontier_distance - _NOSE_M - resolution)
        if last_distance < first_distance:
            continue
        steps = min(width + height, math.floor((last_distance - first_distance) / resolution) + 1)
        for step in range(steps):
            distance = first_distance + step * resolution
            pose = (robot_pose[0] + distance * ray_x, robot_pose[1] + distance * ray_y, yaw)
            if _footprint_free(geometry, data, pose):
                return pose
    return None


def observation_pose(grid, frontier_points, robot_pose, *, startup_standoff=False):
    """Return the first supported, padded free-side pose in upstream point order."""
    try:
        if not _finite_vector(robot_pose, 3) or not isinstance(frontier_points, (tuple, list)):
            return None
        geometry = _grid_geometry(grid)
        width, height, resolution, (origin_x, origin_y, origin_yaw) = geometry
        cos_origin, sin_origin = math.cos(origin_yaw), math.sin(origin_yaw)
        startup_rays = []
        for point in frontier_points:
            if not _finite_vector(point, 2):
                continue
            dx, dy = point[0] - origin_x, point[1] - origin_y
            col = math.floor((cos_origin * dx + sin_origin * dy) / resolution)
            row = math.floor((-sin_origin * dx + cos_origin * dy) / resolution)
            if not (0 <= col < width and 0 <= row < height):
                continue
            if grid.data[row * width + col] != -1:
                continue

            local_x, local_y = (col + .5) * resolution, (row + .5) * resolution
            x = origin_x + cos_origin * local_x - sin_origin * local_y
            y = origin_y + sin_origin * local_x + cos_origin * local_y
            startup_ray = None
            if startup_standoff:
                dx, dy = x - robot_pose[0], y - robot_pose[1]
                ray_yaw = math.atan2(dy, dx)
                length = math.hypot(dx, dy)
                if (0.0 < length < math.inf
                        and abs(math.remainder(ray_yaw - robot_pose[2], math.tau))
                        <= _STARTUP_HEADING_TOLERANCE):
                    startup_ray = (dx / length, dy / length, ray_yaw, length)
            for dc, dr in _CARDINAL:
                free_col, free_row = col - dc, row - dr
                if not (0 <= free_col < width and 0 <= free_row < height):
                    continue
                if grid.data[free_row * width + free_col] != 0:
                    continue
                forward_x = cos_origin * dc - sin_origin * dr
                forward_y = sin_origin * dc + cos_origin * dr
                if startup_ray is not None:
                    ray_x, ray_y, _, _ = startup_ray
                    parallel = forward_x * ray_x + forward_y * ray_y
                    perpendicular = abs(forward_x * ray_y - forward_y * ray_x)
                    # From the cell center, the ray must cross this FREE neighbor's face.
                    if parallel > perpendicular + _GEOMETRY_EPS:
                        startup_rays.append(startup_ray)
                        startup_ray = None
                yaw = math.atan2(forward_y, forward_x)
                for cells in (1, 2, 3):
                    setback = _NOSE_M + cells * resolution
                    pose = (x - setback * forward_x, y - setback * forward_y, yaw)
                    distance = math.dist(pose[:2], robot_pose[:2])
                    if (
                        _MIN_DISTANCE_M <= distance <= _MAX_DISTANCE_M
                        and _footprint_free(geometry, grid.data, pose)
                    ):
                        return pose
        return _startup_standoff_pose(geometry, grid.data, robot_pose, startup_rays)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None


def _frontier_in_view(geometry, data, points, pose):
    width, height, resolution, (ox, oy, map_yaw) = geometry
    cos_yaw, sin_yaw = math.cos(map_yaw), math.sin(map_yaw)

    def cell(x, y):
        x, y = x - ox, y - oy
        col = math.floor((cos_yaw * x + sin_yaw * y) / resolution)
        row = math.floor((-sin_yaw * x + cos_yaw * y) / resolution)
        if 0 <= col < width and 0 <= row < height:
            return row * width + col
        return None

    camera_x = pose[0] + _CAMERA_X_M * math.cos(pose[2])
    camera_y = pose[1] + _CAMERA_X_M * math.sin(pose[2])
    for point in points:
        if not _finite_vector(point, 2):
            continue
        target = cell(*point)
        if target is None or data[target] != -1:
            continue
        dx, dy = point[0] - camera_x, point[1] - camera_y
        bearing = math.remainder(math.atan2(dy, dx) - pose[2], math.tau)
        if abs(bearing) > _CAMERA_HALF_ANGLE:
            continue
        steps = max(1, math.ceil(math.hypot(dx, dy) / (resolution / 2)))
        for step in range(steps):
            index = cell(camera_x + dx * step / steps, camera_y + dy * step / steps)
            if index is None or (index != target and data[index] != 0):
                break
        else:
            return True
    return False


def observation_candidates(grid, points, robot_pose, radius):
    """Try the existing free-side pose, then short forward observation points."""
    if not isinstance(points, (list, tuple)):
        return
    try:
        geometry = _grid_geometry(grid)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return
    first = observation_pose(grid, points, robot_pose, startup_standoff=True)
    if first is not None:
        yield first

    x, y, yaw = robot_pose
    resolution = geometry[2]
    first_distance = _MIN_DISTANCE_M + resolution / 2
    steps = math.floor((_MAX_DISTANCE_M - first_distance) / resolution) + 1
    for step in range(steps):
        distance = first_distance + step * resolution
        for signed_radius in (0.0, radius, -radius):
            end_yaw = yaw + distance / signed_radius if signed_radius else yaw
            if signed_radius:
                px = x + signed_radius * (math.sin(end_yaw) - math.sin(yaw))
                py = y - signed_radius * (math.cos(end_yaw) - math.cos(yaw))
            else:
                px = x + distance * math.cos(yaw)
                py = y + distance * math.sin(yaw)
            pose = (px, py, end_yaw)
            if (_footprint_free(geometry, grid.data, pose)
                    and _frontier_in_view(geometry, grid.data, points, pose)):
                yield pose


def path_reaches_observation(grid, points, path, goal_xy):
    """Validate the position and view at the heading actually chosen by Nav2."""
    if path.header.frame_id != grid.header.frame_id or len(path.poses) < 2:
        return False
    endpoint = path.poses[-1].pose
    q = endpoint.orientation
    if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=.001):
        return False
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    pose = (endpoint.position.x, endpoint.position.y, yaw)
    start = path.poses[0].pose.position
    standoff = math.hypot(pose[0] - start.x, pose[1] - start.y)
    length = sum(
        math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y)
        for a, b in zip(path.poses, path.poses[1:])
    )
    return (math.dist(pose[:2], goal_xy) <= grid.info.resolution
            and _MIN_DISTANCE_M <= standoff <= _MAX_DISTANCE_M
            and length <= _MAX_DISTANCE_M + grid.info.resolution
            and footprint_is_free(grid, pose)
            and _frontier_in_view(_grid_geometry(grid), grid.data, points, pose))
