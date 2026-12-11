# PiRacer robot description

`robot_description` contains the URDF/Xacro model, visual meshes and their
license notices. `robot_simulation` expands the Xacro and spawns the model.

## Model and assets

- `urdf/piracer.urdf.xacro` describes the chassis, wheels, steering joints and sensor frames.
- `meshes/` contains seven upstream STL meshes: board, chassis, cover, disk, motor, Raspberry Pi and tire.
- `third_party_licenses/` retains the source notices and licenses.
- The optional Gazebo RGB-D camera is a rendered approximation. It does not simulate OAK-D stereo depth or the physical camera mount. The Xacro does not add it by default; the main simulation launch enables it. Images use `/sim_camera` topics.

The vehicle and meshes originate from Sujong Ha's
[`PiRacer-Gazebo-Simulation`](https://github.com/lalywr2000/PiRacer-Gazebo-Simulation)
repository at commit `db9f49c85e4417ec3566d0d87702f49febbd3ee1`. Its MIT
license is included in `third_party_licenses/PiRacer-Gazebo-Simulation-MIT.txt`.

## Drive plugin

The current Xacro loads the local `libpiracer_ackermann_drive.so` library,
based on ROS Humble `gazebo_ros_ackermann_drive`. The launch starts
`ackermann_twist_adapter`, which maps standard `/cmd_vel` commands to the
plugin's `/piracer/ackermann_cmd_vel` topic. The Xacro sets a maximum speed of
`0.20 m/s` and steering angle of `0.554 rad`; the mechanical steering joints
have separate limits of `±0.785398 rad` (`±45°`). The initial PID values have
not been validated in runtime. The plugin does not publish odometry or TF.

The model's explicitly assigned masses total `1.018508 kg` in the expanded
URDF. This is a model parameter, not a measured physical robot mass. At zero
speed the plugin brakes the two rear wheels independently. After 0.5 s without
a received command, it zeros the speed and steering targets using a monotonic
clock and the next control update. This timeout does not guarantee a physical
stop within 0.5 s and does not protect against a stalled physics update.

## Launch

```bash
ros2 launch robot_simulation piracer_sim_base.launch.py
```

The launch selects `sala_laboratoryjna_production.world` and spawns the robot
at `z=0.019 m`. See the
[`robot_simulation` guide](../robot_simulation/README.md) for the full graph.
