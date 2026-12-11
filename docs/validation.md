# Physical thesis source validation

The code snapshot comes from development revision
`f2b695c468552ad824ba81c144736a59e51455b0`. It includes the physical launch
and calibration from that revision. Only the unused detector model paths
were emptied in the shipped configuration. Test selection, attribution,
documentation and CI were prepared for this public source release.

## Offline checks on this snapshot

| Check | Result |
| --- | --- |
| Raspberry Pi 5, Ubuntu 24.04 ARM64, ROS 2 Jazzy | All 7 packages used by the physical launcher built. `piracer_real.launch.py --show-args` loaded without starting its nodes. |
| Ubuntu 22.04 x86-64, ROS 2 Humble | All 10 repository packages built. Gazebo Classic emitted a CMake developer warning about the PkgConfig package name. |
| Python | 163 passed on Jazzy and 163 passed on Humble. The tests cover DriveOwner, the watchdog and PWM through a substitute backend, the SEARCH contract, localization helpers, the scan and RGB-D geometry. |
| C++ | Frontier evaluation passed on Jazzy and Humble. The shared Ackermann braking test passed on Humble. |
| RTAB-Map source patch | Applied to the pinned public RTAB-Map ROS checkout. The two patched files match the historical overlay sources byte for byte. The patched package built on the Pi, and the installed library contains `frame_policy`. |

No physical drive, camera or integrated navigation launch was run for
this validation. The missing public Smac overlay limits
reproduction of the integrated physical launch on stock Jazzy.

## Earlier hardware observations

- A stationary OAK-D Lite / RTAB-Map test on 13 November 2026 published
  an occupancy grid and resolved `map → base_link` during the common
  recording interval. The last grid had 106 × 102 cells at 5 cm per cell.
  One VO result exceeded the 350 ms trial threshold. The published map is
  this stationary capture, without the assumed free start zone.
- A separate RGB-D example reconstructed a point cloud from two captures
  with the PiRacer repositioned by hand. This is a mapping example.
- Physical SEARCH was explored in supervised trials. Some attempts
  selected a goal but stopped before movement or during navigation.
  The trials support reporting subsystem behavior, not a general
  autonomous navigation or hardware stopping guarantee.
- Physical FOLLOW and the full physical SEARCH–ACQUIRE–FOLLOW sequence
  remain unvalidated.
