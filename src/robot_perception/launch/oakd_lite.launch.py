"""Launch the physical PiRacer's OAK-D Lite with its mounting transform."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_launch = PathJoinSubstitution(
        [FindPackageShare("depthai_ros_driver"), "launch", "camera.launch.py"]
    )
    camera_params = PathJoinSubstitution(
        [FindPackageShare("robot_perception"), "config", "oakd_lite_rgbd.yaml"]
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
            launch_arguments={
                "name": "oak",
                "params_file": camera_params,
                "camera_model": "OAK-D-LITE",
                "parent_frame": "base_link",
                "cam_pos_x": "0.159",
                "cam_pos_y": "0.0",
                "cam_pos_z": "0.101",
                "cam_roll": "0.0",
                "cam_pitch": "0.0",
                "cam_yaw": "0.0",
                "publish_tf_from_calibration": "false",
                "rectify_rgb": "true",
                "use_rviz": "false",
                "pointcloud.enable": "false",
            }.items(),
        ),
    ])
