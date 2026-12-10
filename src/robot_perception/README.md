# RGB-D perception

The [OAK-D Lite launch](launch/oakd_lite.launch.py) uses the DepthAI ROS v2
driver for the physical camera. The [profile](config/oakd_lite_rgbd.yaml)
configures a 10 Hz RGB-D stream with depth aligned to RGB. The
[obstacle scan](robot_perception/obstacle_scan.py) projects depth observations
into a planar scan for inspection and navigation.

The package also retains the shared YOLO and target-point code. The physical
launch does not start the YOLO detector. For standalone work with a detector,
supply a legally obtained and compatible ONNX model by setting `model_path`
in a local parameter file. The distributed detector configurations contain
no model paths or weights. Physical FOLLOW is unvalidated.

See the [physical setup guide](../../docs/dependencies/README.md) for the
camera driver and the optional RTAB-Map odometry overlay.
