# Hitachi Navigation

ROS 2 package for a camera-guided mobile robot. The project detects a yellow
floor line and ArUco markers, follows the line, estimates the robot pose from
odometry and known floor markers, and provides monitoring dashboards and a
localization-checking tool.

The package targets ROS 2 Humble on Ubuntu 22.04. Hardware behavior depends on
the camera, marker, robot, and ROS topic configuration; calibrate and test on
your own robot before autonomous operation.

## What is in the project

| Component | Purpose |
|---|---|
| `yellow_line_detector` | Processes compressed camera images, detects yellow tape, and publishes line position/error and debug images. |
| `aruco_detector` | Detects floor ArUco markers, estimates marker pose and distance, and publishes detections and debug images. |
| `line_follower_test` | ROS 2 line-following controller with corner handling, line-loss recovery, and marker approach/stop behavior. It starts disabled and is controlled by a `SetBool` service. |
| `robot_localizer` | Fuses wheel odometry with known floor-marker poses to publish a 2D map pose. Uses the included EKF by default and publishes optional RViz visualization topics. |
| `localization_validator` | Interactive tool for comparing the published pose with manually measured ground truth. |
| `marker_geometry.py` | Converts marker poses between camera, robot-base, and map coordinate frames. |
| `pose_ekf.py` | Standalone planar pose EKF used by the localizer. |
| `gui.html` | Main dashboard: the original simulated transformer/QR view plus a ROS LIVE mode for live telemetry, camera images, line-follower service controls, and gated manual drive. |
| `guikarma.html` | Alternate ROS dashboard. The package launcher currently opens and installs `gui.html`, not `guikarma.html`. |
| `config/aruco_locations.csv` | Known marker IDs and their map-frame `(x, y, yaw)` poses. |
| `Application_of_QR_Code_for_Localization_and_Naviga.pdf` | Project background/reference document. |

## ROS data flow

```text
Camera driver
  └── /webcam/image/compressed
       ├── yellow_line_detector ── /hardware/line_*
       └── aruco_detector ──────── /aruco_*

Wheel odometry (/odom) + ArUco pose + config/aruco_locations.csv
  └── robot_localizer ──────────── /robot_pose_map, /localized, /viz/*

Line detector + ArUco detections
  └── line_follower_test ───────── /cmd_vel

ROS nodes ── rosbridge WebSocket ── browser dashboard (ROS LIVE mode)
```

## Requirements

- ROS 2 Humble and `colcon`.
- ROS dependencies declared in `package.xml`: `rclpy`, `sensor_msgs`,
  `geometry_msgs`, `nav_msgs`, `std_msgs`, `std_srvs`, `visualization_msgs`,
  `ament_index_python`, `launch`, `launch_ros`, and NumPy.
- Python OpenCV with the `cv2.aruco` module for camera detection.
- A camera driver publishing `sensor_msgs/msg/CompressedImage` on
  `/webcam/image/compressed` (the camera driver is not included here).
- `rosbridge_server` for ROS LIVE browser connectivity (optional for the
  simulator and ROS nodes themselves).
- Internet access in the browser for the dashboard's CDN-loaded libraries,
  including ROSLIB for ROS LIVE mode.

Install package dependencies using `rosdep` where available:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
rosdep install --from-paths src --ignore-src -r -y
```

The marker detector also needs OpenCV with ArUco support; verify it with:

```bash
python3 -c "import cv2; print(hasattr(cv2, 'aruco'))"
```

If this prints `False`, install or configure an OpenCV Python build that
includes the ArUco module.

## Build and source

Build from the project root, which contains the `src/` directory:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
colcon list --base-paths src
colcon build --base-paths src --packages-select hitachi_navigation
source install/setup.bash
ros2 pkg prefix hitachi_navigation
```

The `colcon list` output should include `hitachi_navigation`. If the project
is in a different directory, build from that project root instead. Do not
build from an unrelated workspace (for example `~/ros2_ws`) unless this
package is actually under that workspace's `src/` directory.

The GUI launcher installs `gui.html` under the package share directory and
opens it in the system browser.

## Start the system with one command

Start the camera driver and robot base/odometry first; those hardware drivers
are external to this package. Then source the workspace and launch the
navigation nodes together:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
source install/setup.bash
ros2 launch hitachi_navigation system.launch.py
```

The launch file starts both detectors, the localizer, and the line follower.
The line follower remains disabled until explicitly enabled. To also open the
ROS LIVE dashboard, start `rosbridge_server` separately and run:

```bash
ros2 launch hitachi_navigation system.launch.py open_dashboard:=true
```

Use `rosbridge_url:=ws://ROBOT_IP:9090` when the bridge is on another computer.
Other launch arguments include `camera_topic`, `odom_topic`, `cmd_vel_topic`,
`marker_size`, and the camera mounting offsets. The dashboard's Start button
stays disabled until it receives recent camera frames, line-detector data, and
a disabled line-follower state. The line-follower service independently
rejects stale detector data.

## Configure the robot

Before running navigation:

1. Start the camera driver and confirm `/webcam/image/compressed` publishes
   compressed images.
2. Set the ArUco dictionary and physical marker size to match the printed
   markers. `aruco_detector` defaults to the `DICT_4X4_50` dictionary and
   `marker_size=0.03` meters. Its camera intrinsics/distortion values are
   currently calibrated for a Logitech C930e; recalibrate for another camera.
3. Edit `src/hitachi_navigation/config/aruco_locations.csv` to match marker
   IDs and measured map-frame poses. The current file contains IDs 22, 23, 24,
   25, and 0.
4. Calibrate `robot_localizer` camera pitch and camera-to-base offsets. Its
   forward/left offsets default to zero and the node warns that pose fixes
   will be offset until the camera mount is measured.
5. Confirm the command topic used by the robot base and line follower. The
   follower defaults to `/cmd_vel`; use its `cmd_vel_topic` parameter if your
   base uses another topic.

The detector assumes the current camera image geometry and line ROI settings;
adjust those settings in `yellow_line_detector.py` if the camera resolution or
mount changes.

## Run the ROS nodes

In separate terminals, source ROS and the project overlay in each terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
source install/setup.bash
```

Start the camera driver first, then run the package nodes as needed:

```bash
ros2 run hitachi_navigation yellow_line_detector
ros2 run hitachi_navigation aruco_detector
ros2 run hitachi_navigation robot_localizer
ros2 run hitachi_navigation line_follower_test
```

Useful parameters can be overridden with ROS arguments. For example:

```bash
ros2 run hitachi_navigation aruco_detector --ros-args \
  -p camera_topic:=/webcam/image/compressed \
  -p marker_size:=0.03 \
  -p close_distance:=0.20

ros2 run hitachi_navigation robot_localizer --ros-args \
  -p odom_topic:=/odom \
  -p camera_forward_offset:=0.0 \
  -p camera_left_offset:=0.0 \
  -p camera_pitch_deg:=25.0
```

The line follower starts disabled. It enables only when detector data is fresh;
otherwise its service rejects the request. Start/stop it with:

```bash
ros2 service call /line_follower/set_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /line_follower/set_enabled std_srvs/srv/SetBool "{data: false}"
```

## Important ROS topics and service

| Name | Type | Description |
|---|---|---|
| `/webcam/image/compressed` | `sensor_msgs/msg/CompressedImage` | Input to both camera detectors. |
| `/hardware/line_detected` | `std_msgs/msg/Bool` | Whether the yellow line is detected. |
| `/hardware/line_error` | `std_msgs/msg/Float32` | Normalized horizontal line error (`-1` to `+1`), not meters. |
| `/hardware/line_width`, `/hardware/line_y_position` | `std_msgs/msg/Float32` | Detected line size/position measurements. |
| `/hardware/line_near_error`, `/hardware/line_far_error` | `std_msgs/msg/Float32` | Near/far band errors used for corner detection. |
| `/hardware/line_near_detected`, `/hardware/line_far_detected` | `std_msgs/msg/Bool` | Per-frame near/far band detection flags. |
| `/hardware/yellow_line_debug/compressed` | `sensor_msgs/msg/CompressedImage` | Annotated line-detector image. |
| `/aruco_id`, `/aruco_close_id` | `std_msgs/msg/Int32` | Visible marker ID and close-marker event. |
| `/aruco_distance` | `std_msgs/msg/Float32` | Estimated marker distance in meters. |
| `/aruco_visible` | `std_msgs/msg/Bool` | Marker visibility state. |
| `/aruco_pose_camera` | `geometry_msgs/msg/PoseStamped` | Marker pose in the camera frame. |
| `/aruco_debug_image/compressed` | `sensor_msgs/msg/CompressedImage` | Annotated ArUco detector image. |
| `/odom` | `nav_msgs/msg/Odometry` | Wheel odometry input (configurable in the localizer and dashboard). |
| `/robot_pose_map` | `geometry_msgs/msg/Pose2D` | Estimated robot pose in the marker map. |
| `/localized` | `std_msgs/msg/Bool` | Whether a recent, trusted localization fix is available. |
| `/line_follower/enabled` | `std_msgs/msg/Bool` | Line-follower state heartbeat. |
| `/line_follower/set_enabled` | `std_srvs/srv/SetBool` | Enable or disable line following. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Robot velocity command (configurable in the follower). |
| `/viz/localized_pose`, `/viz/odom_only_pose`, `/viz/known_markers` | Odometry/MarkerArray | RViz diagnostic visualization published in the `map` frame. |

## Dashboard

Install `rosbridge_server` on the ROS 2 computer and start the WebSocket server:

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-rosbridge-server
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

Then open the dashboard:

```bash
ros2 run hitachi_navigation open_dashboard \
  --rosbridge ws://ROBOT_IP:9090
```

Replace `ROBOT_IP` with the reachable address of the ROS 2 computer. Use
`--cmd-vel-topic` and `--odom-topic` to override the dashboard topics:

```bash
ros2 run hitachi_navigation open_dashboard \
  --rosbridge ws://192.168.1.20:9090 \
  --cmd-vel-topic /cmd_vel \
  --odom-topic /odom
```

The dashboard opens in SIM mode unless a `--rosbridge` URL is supplied. In
ROS LIVE mode it displays live pose, odometry, line/marker state, and camera
images. The **ROS TOPICS** button exposes the package's line-detector,
ArUco-detector, localizer (including `/localized` and `/viz/*`), and
line-follower topic values and freshness. Start/Pause/Stop use
`/line_follower/set_enabled`; pause and stop both send `data: false`. Manual
drive requires the dashboard to receive a fresh disabled state from the line
follower and requires the operator to arm the manual controls.

Manual drive is limited to `0.10 m/s` and `0.25 rad/s`. Releasing a direction
or losing browser focus sends a zero Twist. This is not a hardware emergency
stop; keep the robot's physical emergency-stop system available. Do not run
multiple controllers that publish to the same velocity topic.

`rosbridge_server` is not included in this package's dependencies. If APT
reports 404 while installing it, the repository index may refer to package
files that are temporarily unavailable; refresh the APT metadata and retry.
See [the Thai setup and troubleshooting guide](src/hitachi_navigation/READMETH.md).

## Localization validation

Run the interactive validator after starting `robot_localizer`:

```bash
ros2 run hitachi_navigation localization_validator
```

Place the robot at a measured location, then enter ground-truth `x y yaw_deg`
using the same map origin and axes as `aruco_locations.csv`. The validator
compares those values with a rolling average of `/robot_pose_map` and reports
position and heading error.

For RViz, set the Fixed Frame to `map` and add the localized pose, odometry-only
pose, and known-marker topics as needed. The localizer does not publish a TF
tree.

## Tests

Run package tests with:

```bash
cd ~/Final_project
source /opt/ros/humble/setup.bash
colcon test --base-paths src --packages-select hitachi_navigation
colcon test-result --verbose
```

The tests cover package style checks, dashboard launcher URL/topic handling,
and line-follower enable/disable safety behavior.

## Micro-ROS serial base

If the robot base communicates over micro-ROS serial, run the agent on the
computer connected to the base board:

```bash
ubuntu@ubuntu-desktop:~/ros2_ws/src/uros_ws$ \
  ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

The serial device name may differ. Check available devices with:

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```