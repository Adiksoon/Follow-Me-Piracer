# PiRacer navigation

[RTAB-Map parameters](config/rtabmap.yaml) configure occupancy mapping.
The physical launcher uses [Nav2 parameters](config/nav2_params.yaml) with
physical overrides for the Hybrid-A* planner, Regulated Pure Pursuit and
the navigation stack. The [prepared-map node](piracer_navigation/start_zone_map.py)
can publish a copy of the occupancy grid with a bounded assumed free startup
area. The raw RTAB-Map grid remains available separately.

See [physical dependencies](../../docs/dependencies/README.md) for the
`SmacPositionOnly` export and the RTAB-Map overlay. Use the
[simulation branch](https://github.com/Adiksoon/Follow-Me-Piracer/tree/main)
for Gazebo walkthroughs.
