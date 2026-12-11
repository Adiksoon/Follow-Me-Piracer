# Physical build and runtime dependencies

## Raspberry Pi build

Use Raspberry Pi 5 with Ubuntu 24.04 ARM64 and ROS 2 Jazzy. Install the
standard ROS development tools, Nav2, RTAB-Map and the message dependencies
from the package manifests. In particular, the physical profile uses
`rtabmap_odom`, `rtabmap_slam`, `nav2_planner`, `nav2_controller`,
`nav2_smac_planner`, `nav2_collision_monitor`, and the Regulated Pure
Pursuit controller. RViz is optional. The physical PWM backend imports
`smbus` (Ubuntu package `python3-smbus`) and
`piracer.vehicles.PiRacerStandard` when the hardware path is explicitly used.
The PiRacer Python library is not vendored here; install it in the same Python
environment that runs the ROS node. Before enabling PWM, check it with
`python3 -c 'from piracer.vehicles import PiRacerStandard'`. Neither library
is needed by the dummy backend.

For an existing ROS 2 Jazzy installation, the physical build and offline
tests use these additional packages:

```bash
sudo apt install python3-colcon-common-extensions python3-pytest python3-smbus \
  python3-numpy python3-opencv python3-yaml ros-jazzy-nav2-bringup \
  ros-jazzy-rtabmap-odom ros-jazzy-rtabmap-slam ros-jazzy-vision-msgs \
  ros-jazzy-cv-bridge ros-jazzy-sensor-msgs-py ros-jazzy-tf2-geometry-msgs
```

Install `ros-jazzy-rviz2` if you want to open the supplied RViz view.
The patch below was verified against the 0.23.13 RTAB-Map core.

The following builds the seven packages used by the physical launch. It
keeps the original package name `robot_simulation`, which also installs the
shared RGB-D odometry YAML. The Gazebo Classic vehicle plugin in
`robot_description` is used by simulation, which stays on the Humble setup
described on [the simulation branch](https://github.com/Adiksoon/Follow-Me-Piracer/tree/main).

```bash
git clone --branch real https://github.com/Adiksoon/Follow-Me-Piracer.git
cd Follow-Me-Piracer
source /opt/ros/jazzy/setup.bash
colcon build --base-paths \
  src/piracer_explore_core src/piracer_gazebo_plugins src/piracer_navigation \
  src/piracer_search src/piracer_state_manager src/robot_perception src/robot_simulation
source install/setup.bash
```

## DepthAI ROS v2

The camera launch requires the v2 package named `depthai_ros_driver` and
its `camera.launch.py`. The project used v2.12.2 on Jazzy with DepthAI
2.31.1. Install `ros-jazzy-depthai-ros-driver` from the Jazzy binary
repository, or source a compatible v2 overlay from
[Luxonis DepthAI ROS](https://github.com/luxonis/depthai-ros). The newer
`depthai_ros_driver_v3` package uses a different launch and parameter API.
Check the sourced environment with
`ros2 pkg prefix depthai_ros_driver` before connecting the camera.

## RTAB-Map odometry with `frame_policy`

The physical launch requests `frame_policy: 2` to keep the newest waiting
RGB-D frame. The tested stock Jazzy 0.23.13 package did not expose this
parameter. The included [backport](rtabmap-frame-policy-jazzy.patch) applies
to [this RTAB-Map ROS source revision](https://github.com/introlab/rtabmap_ros/commit/4c6e81caf952528e4701e800e4299dcfcce19fd3)
and reproduces the two source files used to build the tested odometry
overlay. It adapts the upstream [frame policy change](https://github.com/introlab/rtabmap_ros/commit/6d431a6f97fc982fb13970e55ebcc72951758151)
to the Jazzy 0.23.13 RTAB-Map core. Its upstream
[BSD license](RTABMAP-ROS-LICENSE.txt) is included.

With the matching Jazzy RTAB-Map core and ROS dependencies installed, build
the patched odometry package in a separate workspace:

```bash
source /opt/ros/jazzy/setup.bash
overlay="$HOME/piracer-rtabmap-overlay"
workspace="$PWD"  # Run from the thesis source checkout.
mkdir -p "$overlay/src"
git clone https://github.com/introlab/rtabmap_ros.git "$overlay/src/rtabmap_ros"
git -C "$overlay/src/rtabmap_ros" checkout 4c6e81caf952528e4701e800e4299dcfcce19fd3
git -C "$overlay/src/rtabmap_ros" apply "$workspace/docs/dependencies/rtabmap-frame-policy-jazzy.patch"
(cd "$overlay" && colcon build --base-paths src/rtabmap_ros/rtabmap_odom \
  --allow-overriding rtabmap_odom --cmake-args -DBUILD_TESTING=OFF)
source "$overlay/install/local_setup.bash"
```

In a camera session, `ros2 param get /visual_vo/rgbd_odometry frame_policy`
should return integer 2. Source the matching overlay before starting the
physical profile. The standard `rtabmap_slam` mapper can remain installed
from Jazzy.

## Nav2 `piracer_navigation/SmacPositionOnly`

The launcher adds a separate `SearchHybrid` planner using
`piracer_navigation/SmacPositionOnly` and `goal_heading_mode: ALL_DIRECTION`.
The original ARM64 overlay exported that name as
`nav2_smac_planner::SmacPlannerHybrid`, with support for choosing the goal
heading. The stock Jazzy package checked on the Pi lacks this export and
the required heading mode. The tested overlay is not distributed with
this source release and a public checkout of that exact overlay could not be
verified. A build of this repository therefore does not make the integrated
launch reproducible on stock Nav2. Starting its planner without a
compatible overlay will fail during plugin configuration.

For an existing compatible overlay, source it for the same Jazzy Nav2
underlay and check the exported plugin before startup:

```bash
smac_share=$(ros2 pkg prefix --share nav2_smac_planner)
grep -F 'piracer_navigation/SmacPositionOnly' "$smac_share/smac_plugin_hybrid.xml"
```

An alias alone on the stock Jazzy planner does not provide
`ALL_DIRECTION` behavior. Camera-only startup and offline testing are
available without this planner.
