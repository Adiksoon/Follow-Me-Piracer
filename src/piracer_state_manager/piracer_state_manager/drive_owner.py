"""Apply the filtered adapter's setpoints for one bounded drive episode."""

import math
import threading
import time

from geometry_msgs.msg import Vector3Stamped
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node


COMMAND_AGE_NS = 120_000_000
EPISODE_NS = 750_000_000


class DriveOwner:
    """Receive setpoints in ROS and write PWM in a separate loop."""

    def __init__(self, pwm, *, search_drive=False, multi_goal=False):
        if multi_goal and not search_drive:
            raise ValueError("multi_goal requires search_drive")
        self.pwm = pwm
        self.multi_goal = multi_goal
        self.pending_idle = None
        self.episode_ns = None if search_drive else EPISODE_NS
        self.min_duty, self.max_duty = (0.10, 0.25) if search_drive else (0.0, 0.15)
        self.changed = threading.Condition()
        self.pending = None
        self.active_until = None
        self.episode_until = None
        self.stop_reason = None
        self.last_stamp = time.time_ns()

    def stop(self, reason):
        with self.changed:
            if self.stop_reason is None:
                self.stop_reason = reason
            self.changed.notify()

    def receive(self, msg):
        # Compare message stamps with wall time and enforce the deadline with a steady clock.
        received_ns = time.monotonic_ns()
        wall_now_ns = time.time_ns()
        setpoint_stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        duty, pulse_us = msg.vector.x, msg.vector.y
        with self.changed:
            if self.stop_reason is not None:
                return
            zero = duty == pulse_us == msg.vector.z == 0.0
            if self.multi_goal and zero and setpoint_stamp_ns == 0:
                self.stop("adapter fault")
                return
            if self.multi_goal and self.active_until is not None and received_ns >= self.active_until:
                self.stop("command timeout")
                return
            if zero and not self.multi_goal:
                if self.active_until is not None:
                    self.stop("adapter zero")
                else:
                    self.pending = None
                return
            if not zero and (
                not 0.0 < duty <= self.max_duty
                or duty < self.min_duty
                or not math.isfinite(pulse_us)
                or not 550.0 <= pulse_us <= 1150.0
                or msg.vector.z != 0.0
            ):
                self.stop("invalid setpoint")
                return
            if (
                not self.last_stamp < setpoint_stamp_ns <= wall_now_ns
                or wall_now_ns - setpoint_stamp_ns >= COMMAND_AGE_NS
            ):
                if self.multi_goal or self.active_until is not None:
                    self.stop("stale setpoint")
                return
            self.last_stamp = setpoint_stamp_ns
            # Time already spent in transit counts against the command's validity.
            setpoint_expires_ns = received_ns + COMMAND_AGE_NS - (wall_now_ns - setpoint_stamp_ns)
            if zero:
                self.pending = None
                if self.pending_idle is None:
                    self.pending_idle = setpoint_expires_ns
            else:
                self.pending = (duty, pulse_us, setpoint_expires_ns)
            self.changed.notify()

    def run(self):
        try:
            self._apply_until_stop()
        finally:
            self.pwm.stop()
        return self.stop_reason

    def _apply_until_stop(self):
        while True:
            with self.changed:
                if self.stop_reason is not None:
                    return
                now_ns = time.monotonic_ns()
                active_deadline_ns = None
                if self.active_until is not None:
                    active_deadline_ns = self.active_until
                    if self.episode_until is not None:
                        active_deadline_ns = min(active_deadline_ns, self.episode_until)
                    if now_ns >= active_deadline_ns:
                        self.stop_reason = (
                            "episode limit" if active_deadline_ns == self.episode_until else "command timeout"
                        )
                        return
                # Handle a requested stop before taking a queued drive command.
                idle_deadline_ns = self.pending_idle
                if idle_deadline_ns is not None:
                    if active_deadline_ns is not None:
                        idle_deadline_ns = min(active_deadline_ns, idle_deadline_ns)
                elif self.pending is None:
                    self.changed.wait(
                        None if active_deadline_ns is None
                        else (active_deadline_ns - now_ns) / 1_000_000_000
                    )
                    continue
                else:
                    duty, pulse_us, setpoint_expires_ns = self.pending
                    self.pending = None
                    if now_ns >= setpoint_expires_ns:
                        if self.multi_goal:
                            self.stop("stale setpoint")
                        continue
                    if self.active_until is None:
                        self.active_until = setpoint_expires_ns
                        if self.episode_ns is not None:
                            self.episode_until = now_ns + self.episode_ns
                    pwm_deadline_ns = min(self.active_until, setpoint_expires_ns)
                    if self.episode_until is not None:
                        pwm_deadline_ns = min(pwm_deadline_ns, self.episode_until)
            if idle_deadline_ns is not None:
                self.pwm.stop()
                with self.changed:
                    if time.monotonic_ns() >= idle_deadline_ns:
                        self.stop("output deadline")
                    if self.active_until is not None:
                        print(f"IDLE OFF wall_ns={time.time_ns()}", flush=True)
                    self.pending_idle = None
                    self.active_until = None
                continue
            # The write must finish before the existing deadline, even with a new setpoint queued.
            self.pwm.apply(duty, pulse_us, lambda: self._can_write(pwm_deadline_ns))
            with self.changed:
                if time.monotonic_ns() >= pwm_deadline_ns:
                    self.stop_reason = self.stop_reason or "output deadline"
                self.active_until = setpoint_expires_ns

    def _can_write(self, deadline):
        with self.changed:
            return self.stop_reason is None and self.pending_idle is None and time.monotonic_ns() < deadline


class DummyPwm:
    """Capture applied settings and model OFF on all seven outputs."""

    def __init__(self):
        self.outputs = (0.0,) * 7

    def apply(self, duty, pulse_us, can_write):
        if not can_write():
            return
        self.outputs = (duty, duty, pulse_us, 1.0, 0.0, 1.0, 0.0)
        print(f"APPLIED duty={duty:.2f} servo_us={pulse_us:.3f}", flush=True)

    def stop(self):
        self.outputs = (0.0,) * len(self.outputs)
        print(f"OFF {self.outputs.count(0.0)}/{len(self.outputs)}", flush=True)


def run_owner(pwm, args=None, *, search_drive=False, multi_goal=False):
    """Run the owner with a supplied backend; the installed entry point is dummy."""
    rclpy.init(args=args)
    node = Node("piracer_drive_owner")
    owner = DriveOwner(pwm, search_drive=search_drive, multi_goal=multi_goal)
    node.create_subscription(Vector3Stamped, "actuator_setpoint", owner.receive, 1)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        finally:
            owner.stop("ROS executor stopped")

    receiver = threading.Thread(target=spin)
    receiver.start()
    try:
        reason = owner.run()
        print(f"STOP {reason}", flush=True)
    finally:
        executor.shutdown()
        receiver.join()
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    run_owner(DummyPwm(), args)


def run_physical_owner(args=None, *, search_drive=False, multi_goal=False):
    """Entry for a qualified physical session after its operator authorization."""
    from .piracer_pwm import physical_pwm

    with physical_pwm() as pwm:
        run_owner(pwm, args, search_drive=search_drive, multi_goal=multi_goal)
