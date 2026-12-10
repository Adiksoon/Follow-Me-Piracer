"""Launch physical PiRacer perception, mapping, Nav2 and Search."""

from datetime import datetime, timezone
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav2_map_topic = "/nav2/map"
    zone_drive = LaunchConfiguration("frontier_zone_drive")
    zone_enabled = ParameterValue(zone_drive, value_type=bool)
    minimum_turning_radius = 1.0
    camera_launch = PathJoinSubstitution(
        [FindPackageShare("robot_perception"), "launch", "oakd_lite.launch.py"]
    )
    vo_config = PathJoinSubstitution(
        [FindPackageShare("robot_simulation"), "config", "rtabmap_rgbd_odometry.yaml"]
    )

    mapping_config = PathJoinSubstitution(
        [FindPackageShare("piracer_navigation"), "config", "rtabmap.yaml"]
    )
    rgbd_remappings = [
        ("rgb/image", "/oak/rgb/image_rect"),
        ("depth/image", "/oak/stereo/image_raw"),
        ("rgb/camera_info", "/oak/rgb/camera_info"),
        ("odom", "/visual_odom"),
    ]

    camera = IncludeLaunchDescription(PythonLaunchDescriptionSource(camera_launch))

    def make_odometry(additional_env):
        return Node(
            package="rtabmap_odom",
            executable="rgbd_odometry",
            name="rgbd_odometry",
            namespace="visual_vo",
            output="screen",
            additional_env=additional_env,
            parameters=[
                vo_config,
                {
                    "use_sim_time": False,
                    "publish_tf": True,
                    "qos": 1,
                    "qos_camera_info": 2,
                    # Use the existing physical VO profile under full Nav2 load.
                    "frame_policy": 2,
                    # Accept every second 10 Hz camera frame despite timestamp jitter.
                    "max_update_rate": 5.1,
                    "Vis/MaxFeatures": ParameterValue("400", value_type=str),
                },
            ],
            remappings=rgbd_remappings,
        )

    mapping = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        output="screen",
        parameters=[
            mapping_config,
            {
                "use_sim_time": False,
                "database_path": ParameterValue(
                    LaunchConfiguration("database_path"), value_type=str
                ),
                "qos_image": 1,
                "qos_odom": 1,
                "qos_camera_info": 1,
                "Grid/3D": ParameterValue("true", value_type=str),
                "Grid/RayTracing": ParameterValue("true", value_type=str),
                # Estimate floor normals from the depth samples before voxel averaging.
                "Grid/PreVoxelFiltering": ParameterValue("false", value_type=str),
                "Grid/MinGroundHeight": ParameterValue("-0.08", value_type=str),
                "Grid/MinClusterSize": ParameterValue("14", value_type=str),
            },
        ],
        remappings=rgbd_remappings + [("map", "/map")],
    )
    # Let camera exposure settle before VO and mapping take their first RGB-D pair.
    first_rgb = ExecuteProcess(
        cmd=[
            "timeout", "20s",
            "ros2", "topic", "echo", "/oak/rgb/image_rect", "sensor_msgs/msg/Image",
            "--once", "--no-daemon", "--qos-reliability", "best_effort",
            "--field", "header.stamp",
        ],
        name="wait_for_rgb",
        output="screen",
    )

    def start_rgbd_after_warmup(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg=f"RGB-D startup stopped: RGB wait failed ({event.returncode})")]
        additional_env = None
        if IfCondition(LaunchConfiguration("vo_diagnostics")).evaluate(context):
            package_prefix = Path(get_package_prefix("robot_perception"))
            library = package_prefix / "lib/robot_perception/libpiracer_vo_diagnostics.so"
            if not library.is_file():
                raise RuntimeError(
                    "vo_diagnostics requires robot_perception built with "
                    "-DBUILD_PIRACER_VO_DIAGNOSTICS=ON"
                )
            existing = context.environment.get("LD_PRELOAD")
            additional_env = {"LD_PRELOAD": f"{library}:{existing}" if existing else str(library)}
        return [TimerAction(period=2.0, actions=[make_odometry(additional_env), mapping])]

    start_zone = ExecuteProcess(
        cmd=[
            sys.executable,
            "-m",
            "piracer_navigation.start_zone_map",
            "--ros-args",
            "-p", "use_sim_time:=false",
            "-p", "input_topic:=/octomap_grid",
            "-p", f"output_topic:={nav2_map_topic}",
            "-p", "radius:=1.5",
            "-p", "max_tf_age:=0.30",
        ],
        output="screen",
    )

    nav2_config = PathJoinSubstitution(
        [FindPackageShare("piracer_navigation"), "config", "nav2_params.yaml"]
    )
    nav2_rewrites = {
        "use_sim_time": "false",
        "map_topic": nav2_map_topic,
        "planner_server.ros__parameters.Hybrid.minimum_turning_radius": str(minimum_turning_radius),
        "planner_server.ros__parameters.Hybrid.plugin": "nav2_smac_planner::SmacPlannerHybrid",
    }
    nav2_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_config,
            root_key="",
            param_rewrites=nav2_rewrites,
            convert_types=True,
        )
    )
    search_planner_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_config,
            root_key="",
            key_rewrites={"Hybrid": "SearchHybrid"},
            param_rewrites={
                **nav2_rewrites,
                "planner_server.ros__parameters.Hybrid.plugin": "piracer_navigation/SmacPositionOnly",
                "planner_server.ros__parameters.Hybrid.goal_heading_mode": "ALL_DIRECTION",
                "planner_server.ros__parameters.Hybrid.allow_unknown": zone_drive,
            },
            convert_types=True,
        )
    )
    planner = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        parameters=[
            nav2_params,
            search_planner_params,
            {"planner_plugins": ["Hybrid", "SearchHybrid"]},
        ],
        output="screen",
    )
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        parameters=[nav2_params, {
            "progress_checker_plugins": ["progress_checker"],
            "FollowPath.desired_linear_vel": 0.20,
            # 0.08 m/s maps to 10% duty at the physical 0.20 m/s / 25% scale.
            "FollowPath.regulated_linear_scaling_min_speed": 0.08,
            "FollowPath.min_approach_linear_velocity": 0.08,
            # Follow the final path tangent as the distance to a short goal shrinks.
            "FollowPath.use_fixed_curvature_lookahead": True,
            "FollowPath.curvature_lookahead_dist": 0.55,
            "FollowPath.interpolate_curvature_after_goal": True,
            "enable_stamped_cmd_vel": False,
        }],
        remappings=[("cmd_vel", "/cmd_vel_nav")],
        output="screen",
    )
    drive_config = PathJoinSubstitution(
        [FindPackageShare("piracer_state_manager"), "config", "piracer_real_drive.yaml"]
    )
    obstacle_scan = Node(
        package="robot_perception",
        executable="obstacle_scan_node",
        name="obstacle_scan_node",
        parameters=[drive_config],
        remappings=[
            ("/sim_camera/depth/image_raw", "/oak/stereo/image_raw"),
            ("/sim_camera/depth/camera_info", "/oak/stereo/camera_info"),
        ],
        output="screen",
    )
    collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        parameters=[drive_config, {
            "cmd_vel_in_topic": ParameterValue(IfElseSubstitution(
                zone_drive, "/piracer/search/zone_cmd_vel", "/cmd_vel_nav",
            ), value_type=str),
            "ZoneCorridor.enabled": zone_enabled,
            "live_scan.enabled": zone_enabled,
            "zone_map.enabled": zone_enabled,
        }],
        output="screen",
    )
    zone_guard = ExecuteProcess(
        condition=IfCondition(zone_drive),
        cmd=[sys.executable, "-m", "piracer_state_manager.search_zone_guard"],
        output="screen",
    )
    ackermann_adapter = Node(
        package="piracer_gazebo_plugins",
        executable="ackermann_twist_adapter",
        name="ackermann_twist_adapter",
        parameters=[drive_config, {"multi_goal_search": ParameterValue(
            LaunchConfiguration("multi_goal_search"), value_type=bool)}],
        remappings=[
            ("cmd_vel", "/piracer/cmd_vel_safe"),
            ("actuator_setpoint", "/piracer/calibration/actuator_setpoint"),
        ],
        output="screen",
    )
    drive_owner_dummy = Node(
        condition=IfCondition(LaunchConfiguration("drive_owner_dummy")),
        package="piracer_state_manager",
        executable="drive_owner_dummy",
        remappings=[("actuator_setpoint", "/piracer/calibration/actuator_setpoint")],
        output="screen",
    )
    search_tree = ParameterValue(
        PathJoinSubstitution([
            FindPackageShare("piracer_search"),
            "behavior_trees",
            "search_navigate_to_pose.xml",
        ]),
        value_type=str,
    )
    navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        parameters=[{
            "use_sim_time": False,
            "global_frame": "map",
            "robot_base_frame": "base_link",
            "odom_topic": "/visual_odom",
            "default_nav_to_pose_bt_xml": search_tree,
            "navigators": ["navigate_to_pose"],
            "navigate_to_pose.plugin": "nav2_bt_navigator::NavigateToPoseNavigator",
        }],
        output="screen",
    )
    nav2_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        parameters=[{
            "use_sim_time": False,
            "autostart": True,
            "node_names": ["collision_monitor", "planner_server", "controller_server", "bt_navigator"],
        }],
        output="screen",
    )

    frontier = Node(
        package="piracer_explore_core",
        executable="frontier_eval_node",
        name="piracer_explore_frontier_core",
        parameters=[{"use_sim_time": False, "map_topic": nav2_map_topic}],
        output="screen",
    )
    search = Node(
        package="piracer_search",
        executable="search_node",
        name="piracer_search",
        parameters=[{
            "use_sim_time": False,
            "map_topic": nav2_map_topic,
            "preflight_frontier_goals": zone_enabled,
            "observation_turning_radius": ParameterValue(
                LaunchConfiguration("observation_turning_radius"), value_type=float),
            "behavior_tree": ParameterValue(
                PathJoinSubstitution([
                    FindPackageShare("piracer_search"),
                    "behavior_trees",
                    "physical_search_navigate_to_pose.xml",
                ]),
                value_type=str,
            ),
        }],
        output="screen",
    )

    database_stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    rviz = Node(
        condition=IfCondition(LaunchConfiguration("rviz")),
        package="rviz2",
        executable="rviz2",
        arguments=[
            "-d",
            PathJoinSubstitution([
                FindPackageShare("piracer_state_manager"), "config", "piracer_real.rviz",
            ]),
        ],
        parameters=[{"use_sim_time": False}],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "frontier_zone_drive", default_value="false",
            description="Plan globally through unknown space while checking the local "
                        "Ackermann sweep against the start-zone map and depth scan.",
        ),
        DeclareLaunchArgument(
            "observation_turning_radius", default_value="0.0",
            description="Zero sends ranked frontier centroids directly to Nav2. A positive "
                        "radius enables short observation goals for the same frontiers.",
        ),
        DeclareLaunchArgument("multi_goal_search", default_value="false",
                              description="Allow normal Nav2 stops between physical SEARCH goals."),
        DeclareLaunchArgument(
            "drive_owner_dummy", default_value="false",
            description="Apply adapter setpoints to an isolated dummy backend.",
        ),
        DeclareLaunchArgument("rviz", default_value="false", description="Open the SEARCH view."),
        DeclareLaunchArgument(
            "vo_diagnostics", default_value="false",
            description="Log stage timings and intervening RGB-D frames after a VO gap.",
        ),
        DeclareLaunchArgument(
            "database_path",
            default_value=f"~/.ros/piracer_real_{database_stamp}.db",
            description="RTAB-Map database path. Each launch defaults to a fresh database.",
        ),
        RegisterEventHandler(OnProcessExit(
            target_action=first_rgb,
            on_exit=start_rgbd_after_warmup,
        )),
        camera,
        first_rgb,
        start_zone,
        planner,
        controller,
        navigator,
        obstacle_scan,
        collision_monitor,
        zone_guard,
        ackermann_adapter,
        drive_owner_dummy,
        nav2_lifecycle,
        frontier,
        search,
        rviz,
    ])
