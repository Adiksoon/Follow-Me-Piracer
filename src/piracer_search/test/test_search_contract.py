from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from nav2_msgs.action import ComputePathToPose

from piracer_search.search_node import SearchNode


class Future:
    def __init__(self, value):
        self.value = value

    def result(self):
        return self.value

    def add_done_callback(self, callback):
        self.callback = callback


class Handle:
    accepted = True

    def __init__(self):
        self.cancel_count = 0

    def get_result_async(self):
        return Future(None)

    def cancel_goal_async(self):
        self.cancel_count += 1


class Action:
    def __init__(self):
        self.sent = []

    def send_goal_async(self, goal):
        self.sent.append(goal)
        return Future(None)

    def server_is_ready(self):
        return True


def make_node():
    node = object.__new__(SearchNode)
    node._enabled = True
    node._search_epoch = 0
    node._localization_generation = 0
    node._clock_epoch = 0
    node._map = SimpleNamespace(
        header=SimpleNamespace(frame_id="map"), info=SimpleNamespace(resolution=0.1)
    )
    node._goal_sequence = 0
    node._now_ns = 1_000_000_000
    node._current_ros_time_ns = lambda: node._now_ns
    node._owned_goals = {}
    node._current_goal_token = None
    node._active_goal_token = None
    node._goal_active = False
    node._blacklisted_frontiers = []
    node._progress_timeout_ns = 30_000_000_000
    node._progress_goal_token = None
    node._progress_min_distance = None
    node._progress_started_ns = None
    node._published_marker_keys = set()
    node._action = Action()
    node._logger = SimpleNamespace(info=Mock(), warning=Mock(), debug=Mock())
    node.get_logger = lambda: node._logger
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(
            nanoseconds=node._now_ns, to_msg=lambda: Time(sec=1)
        )
    )
    node.get_parameter = lambda name: SimpleNamespace(value={
        "behavior_tree": "/search.xml", "progress_timeout": 30.0,
    }[name])
    node._localization_pose = lambda frame: (0.0, 0.0, 0.0)
    node._publish_markers = Mock()
    node._drain_odom_info_snapshot = Mock()
    return node


def frontier(name, x, score, min_distance=5.0):
    return {
        "id": name,
        "cluster_id": name,
        "cluster_size": 2,
        "score": score,
        "cost": -score,
        "min_distance": min_distance,
        "pose_world": [x, 2.0, 0.0],
        "frontiers_world": [[x, 1.0], [x, 2.0]],
    }


def evaluation(candidates):
    ranked = sorted(candidates, key=lambda item: -item["score"])
    return {
        "status": "RECOMMENDATION_AVAILABLE" if ranked else "NO_FRONTIERS",
        "clustered": True,
        "candidates": ranked,
        "ranking": [item["id"] for item in ranked],
    }


def test_goal_uses_upstream_centroid_in_map_frame_with_zero_yaw():
    node = make_node()
    candidate = frontier("frontier-0", 4.25, -2.0)

    assert node._send_goal(candidate, "/search.xml")
    goal = node._action.sent[0].pose
    assert goal.header.frame_id == "map"
    assert (goal.pose.position.x, goal.pose.position.y) == (4.25, 2.0)
    assert goal.pose.orientation.z == 0.0
    assert goal.pose.orientation.w == 1.0


def test_observation_plan_admits_xy_with_no_required_arrival_heading(monkeypatch):
    node = make_node()
    node._map.stamp_ns = 123
    node._observation_radius = 1.5
    node._observation_goal_type = ComputePathToPose.Goal
    node._observation_planner = Action()
    node._observation_plan = None
    node._observation_context = None
    node._observation_robot_xy = None
    node._observation_rejected = set()
    monkeypatch.setattr(
        "piracer_search.search_node.observation_candidates",
        lambda *args: iter([(0.35, -0.04, -0.25)]),
    )
    reaches_observation = Mock(return_value=True)
    monkeypatch.setattr("piracer_search.search_node.path_reaches_observation", reaches_observation)
    candidate = frontier("frontier-0", 1.0, 1.0)
    node._plan_observation_candidate(
        {"candidates": [candidate], "ranking": ["frontier-0"]}, "/search.xml"
    )
    assert not node._action.sent
    check = node._observation_planner.sent[0]
    assert check.planner_id == "SearchHybrid"
    assert check.goal.pose.orientation.z == 0.0 and check.goal.pose.orientation.w == 1.0
    path = object()
    result = Future(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                    result=SimpleNamespace(error_code=0, path=path)))
    pending = node._observation_plan
    node._map.stamp_ns = 124
    node._observation_plan_result(result, pending)
    assert not node._action.sent
    reaches_observation.assert_not_called()
    node._map.stamp_ns = 123
    node._observation_plan_result(result, pending)
    reaches_observation.assert_called_once_with(
        node._map, candidate["frontiers_world"], path, (0.35, -0.04)
    )
    goal = node._action.sent[0].pose.pose
    assert (goal.position.x, goal.position.y) == (0.35, -0.04)
    assert goal.orientation.z == 0.0 and goal.orientation.w == 1.0

    node._now_ns += node._progress_timeout_ns + 1
    node._check_progress_timeout()
    second = frontier("frontier-1", 2.0, 0.5)
    node._plan_observation_candidate(
        {"candidates": [candidate, second], "ranking": ["frontier-0", "frontier-1"]},
        "/search.xml",
    )
    assert len(node._observation_planner.sent) == 2
    assert node._observation_plan["candidate"]["id"] == "frontier-1"


def test_changed_top_centroid_replaces_active_goal_without_cancel_or_score_margin():
    node = make_node()
    first = frontier("first", 4.0, 1.0)
    second = frontier("second", 8.0, 1.05)
    node._apply_search_result(evaluation([first]))
    first_token = node._current_goal_token
    first_handle = Handle()
    node._goal_response(Future(first_handle), first_token)

    node._apply_search_result(evaluation([first, second]))

    assert len(node._action.sent) == 2
    assert first_handle.cancel_count == 0
    assert node._current_goal_token != first_token
    assert node._owned_goals[node._current_goal_token]["candidate"] is second
    assert second["score"] - first["score"] < 0.10

    same_point = frontier("same", 8.005, 1.06)
    node._apply_search_result(evaluation([same_point]))
    assert len(node._action.sent) == 2


def test_disable_cancels_only_owned_goal_and_waits_for_terminal_result():
    node = make_node()
    candidate = frontier("owned", 4.0, 1.0)
    node._send_goal(candidate, "/search.xml")
    token = node._current_goal_token

    response = SimpleNamespace()
    node._set_search(SimpleNamespace(data=False), response)
    assert response.success is False
    assert node._owned_goals[token]["cancel_reason"] == "search_disabled"

    handle = Handle()
    node._goal_response(Future(handle), token)
    assert handle.cancel_count == 1
    assert node._has_goal_ownership()
    node._goal_result(Future(SimpleNamespace(status=GoalStatus.STATUS_CANCELED)), token)
    assert not node._has_goal_ownership()

    response = SimpleNamespace()
    node._set_search(SimpleNamespace(data=False), response)
    assert response.success is True


def test_stale_localization_prevents_frontier_pose_request():
    node = make_node()
    node._frontier_pose = SimpleNamespace(publish=Mock())
    node._localization_pose = lambda frame: None

    node._search_tick()

    node._frontier_pose.publish.assert_not_called()
