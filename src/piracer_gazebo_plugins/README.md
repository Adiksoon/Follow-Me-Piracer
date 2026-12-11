# PiRacer Gazebo drive integration

The Xacro model loads the local `libpiracer_ackermann_drive.so` plugin. It is
based on ROS Humble `gazebo_ros_ackermann_drive` 3.9.0 and drives both front
steering joints and both rear wheels. At zero speed it brakes each rear wheel
independently. The local adapter converts `/cmd_vel` into the Ackermann command
on `/piracer/ackermann_cmd_vel`; at effectively zero speed it commands zero
steering because the vehicle cannot turn in place.

The plugin's speed limit is 0.20 m/s and its steering limit is 0.554 rad.
Manual commands sent directly to its Ackermann topic bypass the Nav2 velocity
smoother, though the plugin's own speed and steering limits still apply.
The steering geometry uses a 0.25 m provisional minimum turn radius and a
0.155 m wheelbase. The initial P gains have not been qualified in runtime.
The upstream plugin has no steering-rate limiter or configurable PID
torque cap. Loading it also selects Gazebo's `cone_model` friction setting
for the whole world.

The local plugin source and its change from upstream are documented in
[`robot_description/third_party_licenses/gazebo_ackermann/`](../robot_description/third_party_licenses/gazebo_ackermann/).
The upstream implementation inspected for this integration is pinned to
[`gazebo_ros_pkgs` commit `ae6e5793a31f5927df89cb58007d2a5eb567baa8](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ae6e5793a31f5927df89cb58007d2a5eb567baa8/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp).
