from concurrent.futures import ThreadPoolExecutor
from queue import Queue
import sys
import time
from types import SimpleNamespace

from geometry_msgs.msg import Vector3Stamped
import pytest

from piracer_state_manager.drive_owner import DriveOwner
from piracer_state_manager.piracer_pwm import _PiRacerPwm


def command(duty, pulse_us, *, age_ns=0):
    message = Vector3Stamped()
    seconds, nanoseconds = divmod(time.time_ns() - age_ns, 1_000_000_000)
    message.header.stamp.sec = seconds
    message.header.stamp.nanosec = nanoseconds
    message.vector.x = duty
    message.vector.y = pulse_us
    return message


class RecordingPwm:
    def __init__(self):
        self.applied = Queue()
        self.off = False

    def apply(self, duty, pulse_us, can_write):
        if can_write():
            self.applied.put((duty, pulse_us))

    def stop(self):
        self.off = True


def test_changing_setpoints_stop_and_stay_off():
    pwm = RecordingPwm()
    owner = DriveOwner(pwm)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            owner.receive(command(0.0, 0.0))
            for duty, pulse in ((0.0375, 850.0), (0.1, 550.0), (0.15, 1150.0)):
                owner.receive(command(duty, pulse))
                assert pwm.applied.get(timeout=0.5) == (duty, pulse)
            owner.receive(command(0.0, 0.0))
            assert done.result(timeout=0.5) == "adapter zero"
            owner.receive(command(0.1, 850.0))
            assert pwm.applied.empty()
            assert pwm.off
        finally:
            owner.stop("test cleanup")


@pytest.mark.parametrize("duty,pulse", [
    (-0.01, 850.0), (0.151, 850.0), (float("nan"), 850.0),
    (0.1, 549.9), (0.1, 1150.1), (0.1, float("nan")),
])
def test_invalid_setpoint_stops_output(duty, pulse):
    pwm = RecordingPwm()
    owner = DriveOwner(pwm)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            owner.receive(command(0.15, 850.0))
            assert pwm.applied.get(timeout=0.5) == (0.15, 850.0)
            owner.receive(command(duty, pulse))
            assert done.result(timeout=0.5) == "invalid setpoint"
            assert pwm.applied.empty()
            assert pwm.off
        finally:
            owner.stop("test cleanup")


def test_old_command_does_not_renew_output():
    pwm = RecordingPwm()
    owner = DriveOwner(pwm)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            owner.receive(command(0.1, 850.0))
            assert pwm.applied.get(timeout=0.5) == (0.1, 850.0)
            owner.receive(command(0.1, 750.0, age_ns=400_000_000))
            assert done.result(timeout=0.5) == "stale setpoint"
            assert pwm.applied.empty()
            assert pwm.off
        finally:
            owner.stop("test cleanup")


def test_missing_commands_turn_off():
    pwm = RecordingPwm()
    owner = DriveOwner(pwm)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            owner.receive(command(0.1, 850.0))
            assert pwm.applied.get(timeout=0.5) == (0.1, 850.0)
            assert done.result(timeout=0.5) == "command timeout"
            assert pwm.off
        finally:
            owner.stop("test cleanup")


def test_hardware_backend_changes_steering_without_reenabling_motors(monkeypatch):
    registers = {}

    class MemoryBus:
        def __init__(self, port):
            assert port == 1

        def write_byte_data(self, addr, register, value):
            registers[(addr, register)] = value

        def read_byte_data(self, addr, register):
            return registers[(addr, register)]

        def close(self):
            pass

    monkeypatch.setitem(sys.modules, "smbus", SimpleNamespace(SMBus=MemoryBus))
    pulses = []
    throttle = []
    channel = SimpleNamespace(duty_cycle=0)
    car = SimpleNamespace(
        steering_pwm_controller=SimpleNamespace(frequency=50, channels=[channel]),
        set_throttle_percent=throttle.append,
    )
    pwm = _PiRacerPwm(car)
    for pulse in (850.0, 750.0, 950.0):
        pwm.apply(0.1, pulse, lambda: True)
        pulses.append(channel.duty_cycle)
    assert len(set(pulses)) == 3
    assert throttle == [0.1]
    pwm.stop()
    assert pwm.off
    assert len(registers) == 7 * 4
    for addr, number in ((0x40, 0), (0x60, 0), (0x60, 1), (0x60, 2),
                         (0x60, 5), (0x60, 6), (0x60, 7)):
        base = 0x06 + 4 * number
        assert [registers[addr, base + offset] for offset in range(4)] == [0, 0, 0, 16]


@pytest.mark.parametrize("expected", ["adapter zero", "command timeout"])
def test_goal_episode_keeps_watchdog_after_750_ms(expected):
    pwm = RecordingPwm()
    owner = DriveOwner(pwm, search_drive=True)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            start = time.monotonic()
            while time.monotonic() - start < 0.94:
                owner.receive(command(0.1, 850.0))
                assert pwm.applied.get(timeout=0.11) == (0.1, 850.0)
                time.sleep(0.03)
            assert not done.done()
            stop = time.monotonic()
            if expected == "adapter zero":
                owner.receive(command(0.0, 0.0))
            assert done.result(timeout=0.18) == expected
            assert time.monotonic() - stop < 0.18
            assert pwm.off
        finally:
            owner.stop("test cleanup")


@pytest.mark.parametrize("invalid", [0.099, 0.251])
def test_search_pwm_range(invalid):
    pwm = RecordingPwm()
    owner = DriveOwner(pwm, search_drive=True)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            for duty in (0.10, 0.25):
                owner.receive(command(duty, 850.0))
                assert pwm.applied.get(timeout=0.5) == (duty, 850.0)
            owner.receive(command(invalid, 850.0))
            assert done.result(timeout=0.5) == "invalid setpoint"
            assert pwm.off
        finally:
            owner.stop("test cleanup")


@pytest.mark.parametrize("fault", ["adapter fault", "command timeout", "stale setpoint"])
def test_multi_goal_idle_resumes_and_faults_latch(fault):
    pwm = RecordingPwm()
    owner = DriveOwner(pwm, search_drive=True, multi_goal=True)
    with ThreadPoolExecutor(1) as executor:
        done = executor.submit(owner.run)
        try:
            owner.receive(command(0.10, 850.0))
            assert pwm.applied.get(timeout=0.3) == (0.10, 850.0)
            owner.receive(command(0.0, 0.0))
            time.sleep(0.16)
            assert pwm.off and not done.done()
            owner.receive(command(0.20, 900.0))
            assert pwm.applied.get(timeout=0.3) == (0.20, 900.0)
            if fault == "adapter fault":
                owner.receive(Vector3Stamped())
            elif fault == "stale setpoint":
                owner.receive(command(0.0, 0.0, age_ns=130_000_000))
            assert done.result(timeout=0.3) == fault
            owner.receive(command(0.0, 0.0))
            owner.receive(command(0.20, 900.0))
            assert pwm.applied.empty() and pwm.off
        finally:
            owner.stop("test cleanup")
