"""Filter each physical SEARCH command before the native collision monitor."""

import json
import math
import os
from contextlib import ExitStack
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from piracer_search.observation_goal import _grid_geometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .search_corridor_geometry import (
    LEFT_CURVATURE, LOOKAHEAD_M, RIGHT_CURVATURE, sweep_map_obstacles, sweep_pieces,
    sweep_scan_hits,
)


SECOND_NS = 1_000_000_000
SOURCE_TIMEOUT_NS = 300_000_000
COMMAND_TIMEOUT_NS = 120_000_000
MAX_POSE_AGE_NS = 500_000_000
MAX_COMMAND_SPEED_MPS = .20
# Planning allowance for physical motion, not a measured 25% duty speed cap.
MOTION_ALLOWANCE_MPS = .30
WATCHDOG_NS = 120_000_000
VETO_POINT = ((.4, 0., .1),)  # Inside the existing LiveCorridor stop polygon.
_EVALUATION_ALLOWANCE_NS = 20_000_000
_AGE_BUCKET_NS = 20_000_000


def stamp_ns(stamp):
    return stamp.sec * SECOND_NS + stamp.nanosec


def pose_values(transform):
    p, q = transform.transform.translation, transform.transform.rotation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, values)):
        raise ValueError("nonfinite pose")
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isclose(norm, 1., abs_tol=.01):
        raise ValueError("invalid pose rotation")
    x, y, z, w = (v / norm for v in values[3:])
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return p.x, p.y, yaw


def scan_points(scan):
    limits = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
    if (scan.header.frame_id != "base_link" or not scan.ranges
            or not all(map(math.isfinite, limits)) or scan.angle_increment <= 0
            or not 0 <= scan.range_min < scan.range_max):
        raise ValueError("invalid obstacle scan")
    points = []
    for index, distance in enumerate(scan.ranges):
        if distance == math.inf:  # The real depth projection has no return in this bin.
            continue
        if not scan.range_min <= distance <= scan.range_max:
            raise ValueError("invalid obstacle range")
        angle = scan.angle_min + index * scan.angle_increment
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        # The depth projection rounds the bearing to the nearest angular bin.
        slack = .5 * scan.angle_increment * distance
        points.append((x, y, slack))
    return tuple(points)


def command_values(msg):
    speed, yaw_rate = msg.linear.x, msg.angular.z
    extra = (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)
    if speed == 0 and yaw_rate == 0 and not any(extra):
        return speed, yaw_rate, "command_zero"
    if not 0 < speed <= MAX_COMMAND_SPEED_MPS or not math.isfinite(yaw_rate) or any(extra):
        return speed, yaw_rate, "invalid_command"
    if not RIGHT_CURVATURE <= yaw_rate / speed <= LEFT_CURVATURE:
        return speed, yaw_rate, "invalid_command"
    return speed, yaw_rate, "clear"


def covered_age(age, maximum):
    upper = age + _EVALUATION_ALLOWANCE_NS + _AGE_BUCKET_NS - 1
    return min(maximum, upper // _AGE_BUCKET_NS * _AGE_BUCKET_NS)


def command_sweep(curvature, source_age):
    # Travel before the exact outgoing command can take effect can include
    # previous steering. Only this short prefix uses the full steering range.
    # The new arc includes the independent watchdog tail after its lookahead.
    prefix = MOTION_ALLOWANCE_MPS * (source_age + WATCHDOG_NS) / SECOND_NS
    tail = MOTION_ALLOWANCE_MPS * WATCHDOG_NS / SECOND_NS
    return sweep_pieces(curvature, prefix, LOOKAHEAD_M + tail)


class SearchZoneGuard(Node):
    def __init__(self, pose_log, guard_log, scan_log=None):
        super().__init__("search_zone_guard")
        self._pose_log = pose_log
        self._guard_log = guard_log
        self._scan_log = scan_log
        self._last_pose_stamp = None
        self._map = self._map_key = self._map_result = None
        self._map_reason = "missing_map"
        self._scan = None
        self._scan_reason = "missing_scan"
        self._cmd = None
        self._clear_until = 0

        self._tf_buffer = Buffer(node=self)
        self._tf_listener = TransformListener(self._tf_buffer, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/nav2/map", self._on_map, map_qos)
        self.create_subscription(LaserScan, "/piracer/obstacle_scan", self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel_nav", self._on_command, 1)
        self._veto_pub = self.create_publisher(
            PointCloud2, "/piracer/search/corridor_veto", qos_profile_sensor_data,
        )
        cmd_qos = QoSProfile(depth=1, lifespan=Duration(nanoseconds=COMMAND_TIMEOUT_NS))
        self._cmd_pub = self.create_publisher(Twist, "/piracer/search/zone_cmd_vel", cmd_qos)
        self.create_timer(.04, self._heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_map(self, msg):
        self._map = self._map_key = self._map_result = None
        self._map_reason = "invalid_map"
        if msg.header.frame_id != "map":
            return
        stamp = stamp_ns(msg.header.stamp)
        if not 0 < stamp <= self.get_clock().now().nanoseconds:
            self._map_reason = "invalid_map_stamp"
            return
        try:
            self._map = (_grid_geometry(msg), msg, stamp)
        except ValueError:
            return
        self._map_reason = "clear"

    def _on_scan(self, msg):
        now = self.get_clock().now().nanoseconds
        stamp = stamp_ns(msg.header.stamp)
        if not 0 < stamp <= now:
            self._scan = None
            self._scan_reason = "invalid_scan_stamp"
            return
        if self._scan is not None and stamp <= self._scan[0]:
            return
        try:
            self._scan = (stamp, scan_points(msg))
        except ValueError:
            self._scan = None
            self._scan_reason = "invalid_scan"
            return
        self._scan_reason = "clear"
        if self._scan_log is not None:
            points = [[round(value, 7) for value in point] for point in self._scan[1]]
            self._scan_log.write(json.dumps(dict(
                wall_ns=time.time_ns(), stamp_ns=stamp, hits=points,
            ), separators=(",", ":")) + "\n")

    def _on_command(self, msg, info):
        # The steady clock measures time in this callback. The ROS clock also
        # lets us check the age of the message, pose and scan.
        started = time.monotonic_ns()
        received_ros_ns = self.get_clock().now().nanoseconds
        speed, yaw_rate, cmd_reason = command_values(msg)
        sent_ros_ns = info.get("source_timestamp") or 0
        self._cmd = started, received_ros_ns, speed, yaw_rate, sent_ros_ns
        if cmd_reason != "clear":
            # Stop immediately, including before TF lookup and I/O to trace files.
            self._clear_until = 0
            self._cmd_pub.publish(msg if cmd_reason == "command_zero" else Twist())
            self._publish_veto(received_ros_ns, True)
            self._trace(
                "command", received_ros_ns, started, cmd_reason, None, None, None,
                None, None, None, None, received_ros_ns, None, None,
            )
            return
        pose_stamp, pose, pose_reason = self._latest_pose()
        now = self.get_clock().now().nanoseconds
        input_reason, pose_age, scan_age = self._input_status(now, pose_stamp, pose_reason)
        reason = input_reason
        if reason == "clear" and not self._command_current(now, started, received_ros_ns, sent_ros_ns):
            reason = "stale_command"
        map_result = scan_hits = covered_pose_age_ns = covered_scan_age_ns = None
        if reason == "clear":
            # Check the area the robot could cover under this steering command.
            curvature = yaw_rate / speed
            covered_pose_age_ns = covered_age(pose_age, MAX_POSE_AGE_NS)
            covered_scan_age_ns = covered_age(scan_age, SOURCE_TIMEOUT_NS)
            map_result, scan_hits = self._check_sweep(
                pose, curvature, covered_pose_age_ns, covered_scan_age_ns,
            )
            reason = self._sweep_reason(map_result, scan_hits)

        # Input callbacks run serially. Check source and command ages after
        # rasterization without extending the ages already covered by geometry.
        now = self.get_clock().now().nanoseconds
        input_reason, pose_age, scan_age = self._input_status(now, pose_stamp, pose_reason)
        if input_reason != "clear":
            reason = input_reason
        elif reason == "clear":
            if not self._command_current(now, started, received_ros_ns, sent_ros_ns):
                reason = "stale_command"
            elif pose_age > covered_pose_age_ns or scan_age > covered_scan_age_ns:
                reason = "evaluation_overran_covered_age"

        cloud_stamp = now
        self._clear_until = 0
        if reason == "clear":
            command_time_left_ns = COMMAND_TIMEOUT_NS - max(
                time.monotonic_ns() - started, now - sent_ros_ns,
            )
            # Clearance ends as soon as the scan, command or pose expires.
            pose_expiry = pose_stamp + MAX_POSE_AGE_NS
            expiry = min(self._scan[0] + SOURCE_TIMEOUT_NS, now + command_time_left_ns, pose_expiry)
            cloud_stamp = expiry - SOURCE_TIMEOUT_NS
            self._clear_until = cloud_stamp + SOURCE_TIMEOUT_NS
        self._publish_veto(cloud_stamp, reason != "clear")
        if reason == "clear":
            # Sending the cloud can take time. Do not forward a positive Twist
            # if the covered interval has expired before the handoff.
            now = self.get_clock().now().nanoseconds
            input_reason, pose_age, scan_age = self._input_status(now, pose_stamp, pose_reason)
            if input_reason != "clear":
                reason = input_reason
            elif not self._command_current(now, started, received_ros_ns, sent_ros_ns):
                reason = "stale_command"
            elif now >= self._clear_until or pose_age > covered_pose_age_ns or scan_age > covered_scan_age_ns:
                reason = "evaluation_overran_covered_age"
            if reason != "clear":
                self._clear_until = 0
                cloud_stamp = now
                self._publish_veto(cloud_stamp, True)
        self._cmd_pub.publish(msg if reason == "clear" else Twist())
        self._trace(
            "command", now, started, reason, input_reason, pose_stamp, pose, pose_age,
            scan_age, map_result, scan_hits, cloud_stamp, covered_pose_age_ns, covered_scan_age_ns,
        )

    def _latest_pose(self):
        try:
            transform = self._tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None, None, "missing_pose"
        stamp = stamp_ns(transform.header.stamp)
        try:
            pose = pose_values(transform)
        except ValueError:
            return stamp, None, "invalid_pose"
        if stamp != self._last_pose_stamp:
            self._last_pose_stamp = stamp
            if self._pose_log is not None:
                x, y, yaw = pose
                self._pose_log.write(json.dumps(dict(
                    wall_ns=time.time_ns(), stamp_ns=stamp, x=x, y=y, yaw=yaw,
                )) + "\n")
        return stamp, pose, "clear"

    @staticmethod
    def _command_current(now, started, receipt, source):
        return (0 < source <= receipt <= now
                and now - source < COMMAND_TIMEOUT_NS
                and 0 <= time.monotonic_ns() - started < COMMAND_TIMEOUT_NS)

    def _input_status(self, now, pose_stamp, pose_reason):
        pose_age = now - pose_stamp if pose_stamp is not None else None
        scan_age = now - self._scan[0] if self._scan is not None else None
        if pose_reason != "clear":
            reason = pose_reason
        elif not 0 <= pose_age < MAX_POSE_AGE_NS:
            reason = "stale_pose"
        elif self._scan_reason != "clear":
            reason = self._scan_reason
        elif not 0 <= scan_age < SOURCE_TIMEOUT_NS:
            reason = "stale_scan"
        else:
            reason = self._map_reason
        return reason, pose_age, scan_age

    def _check_sweep(self, pose, curvature, pose_age, scan_age):
        scan_hits = sweep_scan_hits(self._scan[1], command_sweep(curvature, scan_age))
        if scan_hits:
            return None, scan_hits
        key = pose, curvature, pose_age
        if key != self._map_key:
            geometry, msg, _ = self._map
            self._map_result = sweep_map_obstacles(
                geometry, msg.data, pose, command_sweep(curvature, pose_age),
            )
            self._map_key = key
        return self._map_result, scan_hits

    @staticmethod
    def _sweep_reason(map_result, scan_hits):
        if scan_hits:
            return "scan_occupied"
        if map_result is None:
            return "outside_map"
        _, unknown, occupied = map_result
        if occupied:
            return "map_occupied"
        if unknown:
            return "map_unknown"
        return "clear"

    def _heartbeat(self):
        started = time.monotonic_ns()
        pose_stamp, pose, pose_reason = self._latest_pose()
        now = self.get_clock().now().nanoseconds
        input_reason, pose_age, scan_age = self._input_status(now, pose_stamp, pose_reason)
        if input_reason == "clear" and now < self._clear_until:
            return
        self._clear_until = 0
        # Losing the input stream cannot renew movement. Both existing physical
        # watchdogs expire independently, and the heartbeat only emits a veto.
        self._publish_veto(now, True)
        reason = input_reason
        if reason == "clear":
            reason = "missing_command" if self._cmd is None else "no_current_clearance"
        self._trace("heartbeat", now, started, reason, input_reason, pose_stamp, pose,
                    pose_age, scan_age, None, None, now, None, None)

    def _publish_veto(self, cloud_stamp, veto):
        header = Header(
            stamp=Time(nanoseconds=cloud_stamp).to_msg(), frame_id="base_link",
        )
        self._veto_pub.publish(create_cloud_xyz32(header, VETO_POINT if veto else []))

    def _trace(self, event, now, started, reason, input_reason, pose_stamp, pose,
               pose_age, scan_age, map_result, hits, cloud_stamp, pose_bound, scan_bound):
        if self._guard_log is None:
            return
        stamp = self._scan[0] if self._scan is not None else None
        map_stamp = self._map[2] if self._map is not None else None
        cells, unknown, occupied = map_result if map_result is not None else (None, None, None)
        cmd_age = source_age = source_stamp = speed = yaw_rate = None
        if event == "command":
            received, _, speed, yaw_rate, source_stamp = self._cmd
            cmd_age = time.monotonic_ns() - received
            source_age = now - source_stamp if source_stamp else None
            speed = speed if math.isfinite(speed) else None
            yaw_rate = yaw_rate if math.isfinite(yaw_rate) else None
        # Preserve the V1 columns used by summarize.py, status.sh and analysis.
        if input_reason == "clear" and reason in {
            "scan_occupied", "map_occupied", "map_unknown", "outside_map",
        }:
            input_reason = reason
        self._guard_log.write(json.dumps(dict(
            wall_ns=time.time_ns(), now_ns=now, duration_ns=time.monotonic_ns() - started,
            reason=reason, input_reason=input_reason, inputs_ready=input_reason == "clear",
            obs=dict(cells=cells, unknown=unknown, occupied=occupied, scan_hits=hits),
            event=event, map_stamp_ns=map_stamp, pose=pose, pose_covered_age_ns=pose_bound,
            scan_covered_age_ns=scan_bound, cmd_source_stamp_ns=source_stamp,
            cmd_source_age_ns=source_age, scan_finite_points=len(self._scan[1]) if self._scan else None,
            pose_stamp_ns=pose_stamp, pose_age_ns=pose_age, scan_stamp_ns=stamp,
            scan_age_ns=scan_age, cmd_age_ns=cmd_age, cmd_x=speed, cmd_yaw_rate=yaw_rate,
            cloud_stamp_ns=cloud_stamp,
        )) + "\n")


def main(args=None):
    rclpy.init(args=args)
    try:
        with ExitStack() as files:
            pose_log = guard_log = scan_log = None
            directory = os.environ.get("PIRACER_SEARCH_TRACE_DIR")
            if directory:
                path = Path(directory)
                path.mkdir(parents=True, exist_ok=True)
                pose_log = files.enter_context((path / "zone-pose.jsonl").open("a", buffering=1))
                guard_log = files.enter_context((path / "zone-guard.jsonl").open("a", buffering=1))
                scan_log = files.enter_context((path / "zone-scan.jsonl").open("a", buffering=1))
            node = SearchZoneGuard(pose_log, guard_log, scan_log)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
