# PiRacer Follow-Me · Physical robot

[Gazebo simulation on `main`](https://github.com/Adiksoon/Follow-Me-Piracer/tree/main)

This branch presents the physical PiRacer from an engineering thesis project.
A Raspberry Pi 5 processes RGB and stereo depth from an OAK-D Lite mounted
on an Ackermann-steered chassis. The steering servo and drive motor are
controlled by PWM. The physical launch brings together visual odometry,
mapping, obstacle sensing and frontier-based SEARCH.

![Physical PiRacer with its OAK-D Lite mounted above the front axle](docs/images/piracer-oak-d-lite.png)

*Project author's photo, with background retouching assisted by ChatGPT.*

## Architecture

| Layer | Implementation |
| --- | --- |
| RGB-D | [OAK-D Lite launch](src/robot_perception/launch/oakd_lite.launch.py) provides rectified RGB, aligned depth and calibration. The [obstacle scan](src/robot_perception/robot_perception/obstacle_scan.py) projects depth observations into a planar scan. |
| Localization and mapping | RTAB-Map RGB-D odometry estimates motion and publishes `/visual_odom`. RTAB-Map SLAM publishes `/map`. The localization chain is `map → vo_odom → base_link`. |
| SEARCH | [Frontier evaluation](src/piracer_explore_core/src/frontier_eval_node.cpp) ranks boundaries between known and unknown map cells. The [SEARCH node](src/piracer_search/piracer_search/search_node.py) passes selected goals to Nav2, using Hybrid-A* and Regulated Pure Pursuit. |
| Drive | Nav2 commands pass through the collision monitor to the [Ackermann adapter](src/piracer_gazebo_plugins/src/ackermann_twist_adapter.cpp), which uses the [physical calibration](src/piracer_state_manager/config/piracer_real_drive.yaml). [DriveOwner](src/piracer_state_manager/piracer_state_manager/drive_owner.py) checks command freshness and controls [motor and servo PWM](src/piracer_state_manager/piracer_state_manager/piracer_pwm.py). |
| Visualization | The [RViz configuration](src/piracer_state_manager/config/piracer_real.rviz) displays the map, RGB, scan, path and frontiers. |

ACQUIRE and FOLLOW code is present as shared project code. Physical FOLLOW and
the combined physical SEARCH–ACQUIRE–FOLLOW sequence remain unvalidated.
No detector model weights are distributed.

## Build and inspect

The physical setup used Ubuntu 24.04 ARM64, ROS 2 Jazzy and the DepthAI ROS
**v2** driver. A standard Jazzy installation can build the physical source
packages. The complete launch also requires two specific overlays.
See [dependencies and build instructions](docs/dependencies/README.md).

Start with the motor supply physically disconnected. With the project
workspace and a compatible DepthAI v2 overlay sourced, the camera-only
launch is the simplest hardware check:

```bash
ros2 launch robot_perception oakd_lite.launch.py
```

Check `/oak/rgb/image_rect` and `/oak/stereo/image_raw`. Stop this launch
before using the integrated launch so the latter can open the same camera.
With both required overlays installed, inspect mapping and SEARCH on a
stationary robot with the dummy drive backend:

```bash
ros2 launch piracer_state_manager piracer_real.launch.py \
  drive_owner_dummy:=true rviz:=true
```

The launch does not start the physical PWM owner. Keep the motor supply
disconnected for this preview. The optional RViz window requires a display.

## Physical validation

The project recorded stationary mapping and visual odometry on the physical
PiRacer. The example occupancy grid below is a raw RTAB-Map capture with 5 cm
cells and no assumed free start zone. The 3D view uses two OAK-D Lite captures
from before and after the robot was moved by hand.

| Physical occupancy grid | Physical RGB-D point cloud |
| --- | --- |
| ![RTAB-Map occupancy grid from a stationary physical test](docs/images/physical-occupancy-grid.png) | ![Point cloud reconstructed from two physical camera captures](docs/images/physical-rtabmap-cloud.png) |

These captures document the physical mapping subsystem. See
[validation notes](docs/validation.md) for what was checked on this thesis
source snapshot and the scope of earlier drive and SEARCH tests.

## Development and attribution

OpenAI Codex assisted with code changes, test generation, debugging, evidence
analysis and validation. The author made project decisions and reviewed the
work. This thesis source repository keeps a representative test suite; the
extended regression suite is maintained separately.

[Licenses and media provenance](docs/attribution.md)
