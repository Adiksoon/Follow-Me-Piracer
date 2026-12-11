# PiRacer state manager and drive owner

The [physical launch](launch/piracer_real.launch.py) connects the OAK-D Lite,
RTAB-Map and Nav2 to frontier SEARCH. Its optional start-zone guard checks
the short proposed path using the current map and depth scan. The
[Ackermann adapter](../piracer_gazebo_plugins/src/ackermann_twist_adapter.cpp)
computes curvature from requested forward and angular velocity, then uses
the [physical calibration](config/piracer_real_drive.yaml) for servo pulse
width and motor duty cycle.

The [drive owner](piracer_state_manager/drive_owner.py) admits fresh setpoints
and expires commands after the 120 ms watchdog deadline. Zero commands stop
the drive. The physical SEARCH drive calibration maps 0.08–0.20 m/s to
10–25% forward PWM. The dummy backend exercises setpoint handling without
writing PWM. See the [thesis source startup instructions](../../README.md).

The state machine, ACQUIRE and FOLLOW modules are also shared with the
simulation. Their inclusion does not qualify those behaviors on hardware.
