"""PiRacerStandard actuator operations from the existing physical owner."""

from contextlib import closing, contextmanager
import fcntl
import time


LOCK_PATH = "/run/lock/piracer-control.lock"


def _set_servo_pulse(pwm, pulse_us):
    ticks = round(pulse_us / 1_000_000 * pwm.frequency * 4096)
    pwm.channels[0].duty_cycle = ticks << 4


def _stop_all_outputs():
    """Use the existing motor-first FULL_OFF sequence and register readback."""
    from smbus import SMBus

    errors = []

    def disable(bus, address, channel):
        base = 0x06 + 4 * channel
        try:
            bus.write_byte_data(address, base + 3, 0x10)
            for offset in (0, 1, 2):
                bus.write_byte_data(address, base + offset, 0)
            registers = [bus.read_byte_data(address, base + offset) for offset in range(4)]
            if registers != [0, 0, 0, 16]:
                raise OSError(f"FULL_OFF readback mismatch: {registers}")
        except OSError as error:
            errors.append(f"{address:#04x}/{channel}: {error}")
            return False
        return True

    with closing(SMBus(1)) as bus:
        left_off = disable(bus, 0x60, 7)
        right_off = disable(bus, 0x60, 0)
        disable(bus, 0x40, 0)
        if left_off and right_off:
            for channel in (5, 6, 1, 2):
                disable(bus, 0x60, channel)
    if errors:
        raise OSError("; ".join(errors))


@contextmanager
def physical_pwm():
    """Supply run_owner with the real backend after existing physical authorization.

    Opening this backend centers the real servo. The dummy launcher never calls it.
    """
    from piracer.vehicles import PiRacerStandard

    class CalibratedStandard(PiRacerStandard):
        def _warmup(self):
            self.throttle_pwm_controller.channels[7].duty_cycle = 0
            self.throttle_pwm_controller.channels[0].duty_cycle = 0
            self.set_throttle_percent(0.0)
            _set_servo_pulse(self.steering_pwm_controller, 850.0)
            time.sleep(2.0)

    with open(LOCK_PATH, "a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        _stop_all_outputs()
        pwm = None
        try:
            pwm = _PiRacerPwm(CalibratedStandard())
            pwm.stop()
            yield pwm
        finally:
            if pwm is None or not pwm.off:
                _stop_all_outputs()


class _PiRacerPwm:
    def __init__(self, car):
        self.car = car
        self.duty = 0.0
        self.off = False

    def apply(self, duty, pulse_us, can_write):
        if not can_write():
            return
        self.off = False
        _set_servo_pulse(self.car.steering_pwm_controller, pulse_us)
        # Unchanged forward throttle stays active while steering is updated.
        # PiRacerStandard writes direction as part of set_throttle_percent().
        if duty != self.duty and can_write():
            self.car.set_throttle_percent(duty)
            self.duty = duty
            print(f"THROTTLE wall_ns={time.time_ns()} duty={duty:.6f}", flush=True)

    def stop(self):
        if not self.off:
            _stop_all_outputs()
            self.duty = 0.0
            self.off = True
