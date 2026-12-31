# CSD Humanoid Agent Guide

## Purpose

This guide is the source of truth for AI coding agents working in this ROS 2
workspace. It describes current source behavior, not proposed behavior.

The guide was refreshed from the workspace source on 2026-12-26. Source priority
is:

1. `src/<package>/package.xml` and build files
2. Python `setup.py` entry points or CMake targets/install rules
3. Node and launch source
4. Existing tests
5. This guide

Do not infer current behavior from stale `build/`, `install/`, or `log/`
artifacts.

Before editing, verify interfaces with source searches:

```bash
rg -n "create_(publisher|subscription)|declare_parameter|entry_points|Node\\(" src
rg -n "<(depend|exec_depend|test_depend)>|find_package|install\\(" \
  src/*/package.xml src/*/setup.py src/*/CMakeLists.txt
```

## Scope and project state

This is a ROS 2 workspace for the KH-HUMANOID project. The ROS distribution is
Jazzy, the build tool is colcon, and the workspace is located at the repository
root.

Do not assume that a package with a scaffolded directory is implemented. At
present:

- `csd_humanoid_bringup` contains package metadata and a draft SLAM Toolbox
  YAML parameter file, but no launch file or coordination node.
- `csd_humanoid_camera` contains an implemented NVIDIA IMX219 camera node.
- `csd_humanoid_lidar` contains three implemented `/scan` processing nodes.
- `csd_humanoid_perception` contains a YOLO26 camera inference node.
- `csd_humanoid_fusion` contains one temporary odometry test node.
- `csd_humanoid_description` contains a humanoid Xacro model and a display
  launch file.
- `sllidar_ros2` is an implemented C++ Slamtec RPLIDAR driver package included
  in this workspace.

Do not invent additional custom interfaces. Reuse the exact names documented
below until a task explicitly changes and synchronizes the node, launch files,
URDF, parameters, and documentation.

Known implementation status:

- Camera: `camera_node` is hardware-specific to Jetson/NVIDIA Argus and sensor
  ID `0`; it is not a generic USB camera implementation.
- LiDAR: the upstream `sllidar_ros2` driver is implemented, and the custom
  `csd_humanoid_lidar` package provides obstacle logging, clustering markers,
  and PointCloud2 conversion.
- Perception: `yolo26_node` performs GPU-backed YOLO inference on camera images,
  publishing annotated images and JSON detection data. It requires a CUDA GPU
  and a locally available model file.
- Fusion: `temporary_odometry_node` is stationary test-only code.
- Bringup: no launch or coordination node exists.

## Repository layout

```text
CSD_humanoid/
├── src/
│   ├── csd_humanoid_bringup/
│   ├── csd_humanoid_camera/
│   ├── csd_humanoid_description/
│   ├── csd_humanoid_fusion/
│   ├── csd_humanoid_lidar/
│   ├── csd_humanoid_perception/
│   └── sllidar_ros2/
├── build/      colcon build artifacts
├── install/    installed workspace environment
└── log/        build and test logs
```

Edit source files only under `src/` unless the user explicitly requests a change
to generated or session documentation. Treat `build/`, `install/`, and `log/`
as disposable generated output.

## Package map

### `csd_humanoid_bringup`

Python package intended to coordinate the complete robot system.

- Build type: `ament_python`
- Dependencies: `rclpy`, `launch`, `launch_ros`
- Implement nodes in `csd_humanoid_bringup/`
- Register Python entry points in `setup.py`
- Store launch files in `launch/`
- Store shared parameters in `config/`

This package is currently a scaffold with no Python source node or launch file.
It includes
`src/csd_humanoid_bringup/config/mapper_params_online_async.yaml`, a draft
SLAM Toolbox configuration with mapping mode enabled. The configuration uses:

- `/scan` as `scan_topic`
- `odom` as `odom_frame`
- `map` as `map_frame`
- `base_link` as `base_frame`
- a 0.05 m map resolution

The YAML is not installed or launched by the package yet. `setup.py` has no
`launch/` or `config/` install entries, so AI agents must add those entries
before referring to the file as an available installed package resource.

### `csd_humanoid_camera`

Python package for camera acquisition.

- Build type: `ament_python`
- Dependencies: `rclpy`, `sensor_msgs`, `std_msgs`, `cv_bridge`
- Implemented executable: `camera_node`
- Node name: `csd_humanoid_camera_node`
- Published topic: `/camera/image_raw` (`sensor_msgs/msg/Image`)
- QoS: `qos_profile_sensor_data`
- Frame: `camera_link`
- Parameters: `width=1920`, `height=1080`, `fps=30`,
  `frame_id=camera_link`, `topic=/camera/image_raw`
- Image encoding: `bgr8`
- Hardware assumption: NVIDIA Argus GStreamer pipeline with
  `nvarguscamerasrc sensor-id=0`

Run after building:

```bash
source install/setup.bash
ros2 run csd_humanoid_camera camera_node
```

Override parameters as needed:

```bash
ros2 run csd_humanoid_camera camera_node \
  --ros-args -p width:=1280 -p height:=720 -p fps:=30 \
  -p frame_id:=camera_link -p topic:=/camera/image_raw
```

The node uses Jetson-specific GStreamer elements and may fail on a machine
without NVIDIA Argus support. Its `package.xml` declares `rclpy`,
`sensor_msgs`, `std_msgs`, and `cv_bridge`; OpenCV and GStreamer are runtime
dependencies that must be present on the host.

### `csd_humanoid_lidar`

Python package for project-specific LiDAR processing.

- Build type: `ament_python`
- Dependencies: `rclpy`, `sensor_msgs`, `std_msgs`,
  `sensor_msgs_py`, `visualization_msgs`
- Implemented executables:
  - `lidar_obstacle_node`
  - `lidar_clustering_node`
  - `lidar_pointcloud_node`

`lidar_obstacle_node`:

- Node name: `lidar_obstacle_node`
- Subscribes to `/scan` (`sensor_msgs/msg/LaserScan`)
- Parameters: `warning_distance=1.0`, `danger_distance=0.5`
- Splits valid readings into front, left, right, rear, and 360-degree sectors,
  and logs minimum distance and status once per second

`lidar_clustering_node`:

- Node name: `lidar_clustering_node`
- Subscribes to `/scan` (`sensor_msgs/msg/LaserScan`)
- Publishes `/lidar/clusters`
  (`visualization_msgs/msg/MarkerArray`)
- Parameters: `jump_distance=0.15`, `min_cluster_points=3`,
  `max_cluster_points=500`, `marker_diameter=0.12`

`lidar_pointcloud_node`:

- Node name: `lidar_pointcloud_node`
- Subscribes to `/scan` (`sensor_msgs/msg/LaserScan`)
- Publishes `/pcl_objects` (`sensor_msgs/msg/PointCloud2`)
- Converts valid 2D scan points into an XYZ32 PointCloud2 message

Run the LiDAR processing nodes after the RPLIDAR driver is publishing `/scan`:

```bash
source install/setup.bash
ros2 run csd_humanoid_lidar lidar_obstacle_node
ros2 run csd_humanoid_lidar lidar_clustering_node
ros2 run csd_humanoid_lidar lidar_pointcloud_node
```

Override obstacle or clustering parameters with `--ros-args -p ...:=...`.
For example:

```bash
ros2 run csd_humanoid_lidar lidar_obstacle_node \
  --ros-args -p warning_distance:=1.0 -p danger_distance:=0.5

ros2 run csd_humanoid_lidar lidar_clustering_node \
  --ros-args -p jump_distance:=0.15 -p min_cluster_points:=3
```

The actual hardware driver is currently the separate `sllidar_ros2` package.
Do not duplicate the driver in this package unless a project-specific wrapper
is explicitly required.

### `csd_humanoid_perception`

Python package for GPU-backed camera object detection.

- Build type: `ament_python`
- Implemented executable: `yolo26_node`
- Node name: `csd_humanoid_yolo26_node`
- Subscribes to `/camera/image_raw` (`sensor_msgs/msg/Image`) using
  `qos_profile_sensor_data`
- Publishes annotated images to `/camera/image_annotated`
  (`sensor_msgs/msg/Image`) using `qos_profile_sensor_data`
- Publishes detection data to `/camera/detections` (`std_msgs/msg/String`,
  JSON-encoded)
- Parameters: `model_path=~/CSD_humanoid/yolo26n.pt`, `confidence=0.5`,
  `image_topic=/camera/image_raw`, `annotated_topic=/camera/image_annotated`,
  `detection_topic=/camera/detections`
- `confidence` can be changed at runtime and must stay in `[0.0, 1.0]`.
- Startup fails if `torch.cuda.is_available()` is false. The node selects CUDA
  device `0` and loads the configured model path with Ultralytics YOLO.
- Each detection JSON object has `class_id`, `class_name`, `confidence`, and
  `bbox_xyxy` fields. `bbox_xyxy` is `[x1, y1, x2, y2]` in image pixels.
- The annotated image preserves the input image header. Detection JSON includes
  the input `frame_id` and timestamp seconds in `stamp_sec`.

Run after building in an environment with CUDA, PyTorch, Ultralytics, OpenCV,
and the ROS `cv_bridge` dependencies available:

```bash
source install/setup.bash
ros2 run csd_humanoid_perception yolo26_node
```

Override the model or topics with ROS parameters, for example:

```bash
ros2 run csd_humanoid_perception yolo26_node \
  --ros-args -p model_path:=/path/to/yolo26n.pt -p confidence:=0.6
```

The model file is not included or installed by this package. Its `package.xml`
declares `rclpy`, `sensor_msgs`, `cv_bridge`, `std_msgs`, and `geometry_msgs`.
The source also imports `rcl_interfaces`, `torch`, `cv2`, and `ultralytics`,
which are not declared in the package metadata. Provide these dependencies in
the deployment environment; `torch` must have working CUDA support. The
currently declared `geometry_msgs` dependency is not used by this node.

### `csd_humanoid_fusion`

Python package containing temporary fusion and odometry test code.

- Build type: `ament_python`
- Dependencies: `rclpy`, `sensor_msgs`, `std_msgs`, `geometry_msgs`,
  `nav_msgs`, `tf2_ros`
- Define and validate frame names and timestamp behavior explicitly

- Implemented executable: `temporary_odometry_node`
- Node name: `temporary_odometry_node`
- Publishes: `/odom` (`nav_msgs/msg/Odometry`) at 10 Hz
- Broadcasts dynamic TF: `odom` -> `base_link`
- Pose and velocity are always zero
- Covariance is filled on the six diagonal entries with `999.0`
- This node is not real odometry and must not be used for navigation or
  localization validation

Run after building:

```bash
source install/setup.bash
ros2 run csd_humanoid_fusion temporary_odometry_node
```

AI agents must preserve the explicit warning that this is stationary test-only
output. Do not silently replace or extend it as if it were a measured odometry
source.

### `csd_humanoid_description`

CMake package containing the robot model and visualization resources.

- Build type: `ament_cmake`
- Model:
  `src/csd_humanoid_description/urdf/kh_humanoid.urdf.xacro`
- Launch:
  `src/csd_humanoid_description/launch/display.launch.py`
- Dependencies: `xacro`, `robot_state_publisher`,
  `joint_state_publisher`, `joint_state_publisher_gui`, `rviz2`

The model currently uses placeholder box, sphere, and cylinder dimensions.
Its fixed joints include:

- `base_link` to `torso_link`
- `torso_link` to `head_link`
- `torso_link` to left and right arms
- `base_link` to left and right legs
- `base_link` to `laser_link`
- `base_link` to `camera_link`

The placeholder camera mount is located at `(0.10, 0, 0.10)` relative to
`base_link`, while the LiDAR mount is at `(0, 0, 0.10)`. These offsets do not
come from measured hardware placement and must not be presented as validated
calibration data.

The URDF LiDAR link name is `laser_link`, while the default A1 launch frame
ID is `laser`. These names are not equivalent. Treat this as an unresolved
frame mismatch, not as established matching geometry.

Run the model with:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch csd_humanoid_description display.launch.py
```

The launch file executes `joint_state_publisher` and
`robot_state_publisher`; it does not start RViz.

Before changing `CMakeLists.txt`, remember that it installs `urdf`, `launch`,
`meshes`, `config`, and `worlds` directories. Missing directories are not
valid install targets, so create them before adding them to the install rule or
adjust the install rule to match actual package resources.

### `sllidar_ros2`

Implemented C++ Slamtec RPLIDAR package.

- Build type: `ament_cmake`
- Executables: `sllidar_node`, `sllidar_client`
- Supported launch assets include A1, A2M7, A2M8, A2M12, A3, C1, S1, S2,
  S2E, S3, and T1 models
- Standard serial launch arguments include `channel_type`, `serial_port`,
  `serial_baudrate`, `frame_id`, `inverted`, `angle_compensate`, and
  `scan_mode`
- The A1 launch defaults to `/dev/ttyUSB0`, baud rate `115200`, frame `laser`,
  and angle compensation enabled

Run the A1 node with:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py
```

Hardware launch parameters can be overridden, for example:

```bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py \
  serial_port:=/dev/ttyUSB0 serial_baudrate:=115200 frame_id:=laser
```

Serial device access may require udev configuration. Do not use broad
filesystem permission changes for routine development. Prefer the package's
`scripts/create_udev_rules.sh` and `scripts/rplidar.rules`.

## Environment setup

Source the ROS environment and the workspace overlay. From the workspace root:

```bash
cd /home/mongkul/CSD_humanoid
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

The workspace overlay is normally installed under `install/setup.bash`.

Build and test commands:

```bash
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

Package-specific build and test:

```bash
colcon build --symlink-install --packages-select csd_humanoid_camera
colcon test --packages-select csd_humanoid_camera
colcon test-result --verbose
```

Do not delete `build/`, `install/`, or `log/` for an ordinary rebuild. Only
clean generated directories when the user explicitly requests a clean build or
when a stale build is the diagnosed problem.

## Source conventions

### Python nodes

Use the standard `rclpy` lifecycle pattern:

```python
import rclpy
from rclpy.node import Node


class MyNode(Node):
    def __init__(self):
        super().__init__("my_node")


def main(args=None):
    rclpy.init(args=args)
    node = MyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
```

Register a Python node in `setup.py`:

```python
entry_points={
    "console_scripts": [
        "my_node = csd_humanoid_camera.my_node:main",
    ],
},
```

Keep node filenames and entry point names aligned with the package module.
Handle shutdown and destroy resources before raising or exiting.

### Dependencies

Keep all dependency declarations synchronized:

- Declare ROS dependencies in `package.xml`
- Declare Python package metadata and entry points in `setup.py`
- Declare CMake dependencies with `find_package(... REQUIRED)`
- Declare CMake package dependencies in `package.xml`
- Do not import or link an undeclared dependency

For `ament_cmake` packages, ensure resources are covered by `install(...)`
rules and executable targets are registered for installation.

### Launch files

Prefer Python launch files. Launch files should:

- Use `FindPackageShare` or `ament_index_python` instead of absolute paths
- Declare hardware and topic configuration as launch arguments
- Use descriptive node names and explicit namespaces
- Use package-relative configuration for YAML and URDF resources
- Avoid silently changing frame IDs or remappings

Use `DeclareLaunchArgument` for meaningful user overrides. Preserve upstream
package launch behavior unless the task explicitly changes it.

### Frames and sensors

The current Xacro defines `base_link`, `torso_link`, `head_link`,
`left_arm_link`, `right_arm_link`, `left_leg_link`, `right_leg_link`,
`laser_link`, and `camera_link`.

There is currently a known frame-name mismatch:

- The URDF defines the LiDAR mount as `laser_link`.
- The SLLIDAR launch files default to the frame ID `laser`.

Do not claim that these frames match. When adding a real LiDAR integration,
choose one frame name and update the URDF joint/link, SLLIDAR launch parameter,
sensor message expectations, and documentation together. The same rule applies
to `odom`, `base_link`, and sensor frames.

Until an owner supplies measured dimensions or a TF convention, treat these
as placeholders. Do not present generated PDFs or provisional model geometry as
validated robot geometry.

For RPLIDAR launch use the frame ID specified for the current integration.
The current upstream default is `laser`, but the URDF currently publishes
`laser_link`. Resolve this mismatch before interpreting scan data in TF.

## Testing and validation

Implemented executable smoke tests:

- Camera: run `ros2 run csd_humanoid_camera camera_node` only on the target
  Jetson hardware or environment with NVIDIA Argus/GStreamer. Inspect
  `/camera/image_raw` with `ros2 topic hz` and `ros2 topic echo --once`.
- LiDAR: start the RPLIDAR driver and confirm `/scan` with
  `ros2 topic hz /scan`, then run each custom LiDAR node and confirm:
  - `lidar_obstacle_node` logs sector status without publishing a status topic
  - `lidar_clustering_node` publishes `/lidar/clusters`
  - `lidar_pointcloud_node` publishes `/pcl_objects`
- Temporary odometry: run
  `ros2 run csd_humanoid_fusion temporary_odometry_node`, confirm
  `/odom` publishes a stationary zero pose, and check the `odom` to
  `base_link` TF. It must be clearly identified as placeholder behavior.

The five custom Python packages include standard ament lint tests:

- `ament_copyright`
- `ament_flake8`
- `ament_pep257`
- `pytest`

Perception smoke test: on the target CUDA environment, run
`ros2 run csd_humanoid_perception yolo26_node`, confirm the camera input is
available, and inspect `/camera/image_annotated` and `/camera/detections`.
The detection topic contains JSON with `frame_id`, `stamp_sec`, and a
`detections` array. A missing model file or unavailable CUDA device prevents
the node from starting.

Before finishing a code change:

1. Read the relevant `package.xml` and `setup.py` or `CMakeLists.txt`.
2. Build the smallest affected package set.
3. Run package tests.
4. Source `install/setup.bash`.
5. Confirm package discovery with `ros2 pkg list` or `ros2 pkg prefix`.
6. Inspect `log/latest_build/` or `log/build_*/` if a build fails.
7. For runtime changes, launch or query the relevant node and confirm its
   interface using `ros2 node`, `ros2 topic`, or `ros2 param`.

Do not report a build or test as successful unless the relevant commands
actually passed.

## Implementation workflow

1. Identify the relevant package under `src/`.
2. Read its build metadata before editing.
3. Inspect existing launch files and source conventions before creating
   interfaces.
4. Confirm or define topic names, message types, frame IDs, parameters,
   namespaces, and hardware assumptions.
5. Update package metadata and setup/CMake installation rules.
6. Implement the focused node or resource.
7. Add or update the smallest relevant tests.
8. Build and test the affected package.
9. Source the overlay and verify runtime discovery or launch behavior.
10. Update this guide when the workspace gains implementation or changes
    project conventions.

## Interface change checklist

A topic, message, parameter, executable, launch argument, QoS, frame, or TF
change must be synchronized across every relevant location:

- `package.xml` dependencies
- `setup.py` entry points or CMake targets/install rules
- Node declarations and callbacks
- Launch files and remappings
- YAML configuration
- URDF links and joints
- Tests and smoke-test instructions
- This guide

Do not implement a new public interface in only one location. Use package
relative resources and do not add install targets for directories or files that
do not exist.

## Metadata and placeholders

The five custom Python packages currently have TODO package descriptions,
`mongkul@todo.todo` maintainer addresses, and TODO license declarations.
`csd_humanoid_description` has maintainer `mongkul@todo.todo` and license
`Apache-2.0`. `sllidar_ros2` is upstream metadata and declares BSD license
information.

Do not invent product descriptions or replace license metadata without owner
confirmation. The TODO fields are existing placeholders, not proof that
a license or maintainer was decided.
