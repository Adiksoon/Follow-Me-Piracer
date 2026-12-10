import math

import pytest
from geometry_msgs.msg import Twist
from piracer_search.observation_goal import PATH_PADDED

from piracer_state_manager.search_corridor_geometry import (
    LEFT_CURVATURE, RIGHT_CURVATURE, sweep_map_obstacles, sweep_pieces, sweep_scan_hits,
)
from piracer_state_manager.search_zone_guard import command_values


@pytest.mark.parametrize("curvature", [RIGHT_CURVATURE, -.4, 0., .4, LEFT_CURVATURE])
def test_command_sweep_contains_each_padded_corner_along_the_arc(curvature):
    length = .64
    pieces = sweep_pieces(curvature, 0., length)
    for i in range(101):
        distance = length * i / 100
        yaw = curvature * distance
        c, s = math.cos(yaw), math.sin(yaw)
        x = s / curvature if curvature else distance
        y = (1 - c) / curvature if curvature else 0.
        corners = [(x + c*dx - s*dy, y + s*dx + c*dy, 0.) for dx, dy in PATH_PADDED]
        assert sweep_scan_hits(corners, pieces) == len(corners)


def test_unknown_on_an_opposite_turn_does_not_block_straight_command():
    geom = (80, 80, .05, (-2., -2., 0.))
    data = [0] * (80 * 80)
    row, col = 34, 53   # x = .675 m, y = -.275 m
    index = row * 80 + col
    straight = sweep_pieces(0., .02, .64)
    right = sweep_pieces(RIGHT_CURVATURE, .02, .64)
    for value, expected in ((-1,(1,0)), (100,(0,1))):
        data[index] = value
        assert sweep_map_obstacles(geom, data, (0., 0., 0.), straight)[1:] == (0, 0)
        assert sweep_map_obstacles(geom, data, (0., 0., 0.), right)[1:] == expected
    assert sweep_map_obstacles(geom, data, (1.99, 1.99, 0.), straight) is None
    measured = [(.675, -.275, .005)]
    assert sweep_scan_hits(measured, straight) == 0
    assert sweep_scan_hits(measured, right) == 1


def test_drive_command_requires_forward_motion_inside_calibrated_curvature():
    cmd = Twist()
    assert command_values(cmd)[2] == "command_zero"
    cmd.linear.x = .2
    assert command_values(cmd)[2] == "clear"
    cmd.angular.z = 1.
    assert command_values(cmd)[2] == "invalid_command"
