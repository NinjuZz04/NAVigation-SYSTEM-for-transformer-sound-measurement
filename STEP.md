# Hitachi Navigation - System Operation Guide

This document explains how to build, configure, start, operate, and stop the
Hitachi Navigation ROS 2 system.

## 1. System overview

The system uses a camera to detect:

- a yellow floor line;
- floor ArUco markers;
- the robot position using wheel odometry and known marker locations.

The main ROS 2 package is `hitachi_navigation`. It contains camera detectors,
a line-following controller, a map localizer, a localization validator, and a
browser dashboard.

```text
Camera driver
  -> /webcam/image/compressed
       -> yellow_line_detector -> /hardware/line_* -> line_follower_test
       -> aruco_detector       -> /aruco_*        -> line_follower_test
                                                -> robot_localizer

Wheel odometry (/odom)
  -> robot_localizer -> /robot_pose_map -> dashboard / localization tools

line_follower_test or dashboard manual controls
  -> /cmd_vel -> robot base

rosbridge_server -> browser dashboard (ROS LIVE mode)
```

## 2. Package structure

| File or directory | Purpose |
|---|---|
| `hitachi_navigation/yellow_line_detector.py` | Detects the yellow line and publishes line position, width, and near/far data. |
| `hitachi_navigation/aruco_detector.py` | Detects ArUco markers and estimates distance and camera-frame pose. |
| `hitachi_navigation/line_follower_test.py` | Controls line following, marker stops, corner turns, recovery, and enable/disable state. |
| `hitachi_navigation/robot_localizer.py` | Combines odometry with known marker locations. |
| `hitachi_navigation/pose_ekf.py` | Implements the 2D position EKF. |
| `hitachi_navigation/marker_geometry.py` | Converts marker and robot poses between camera, base, and map frames. |
| `hitachi_navigation/localization_validator.py` | Compares estimated pose with manually measured ground truth. |
| `hitachi_navigation/gui.html` | SIM and ROS LIVE dashboard. |
| `hitachi_navigation/gui_launcher.py` | Opens the dashboard and passes ROS bridge/topic arguments. |
| `config/aruco_locations.csv` | Known ArUco marker IDs and map-frame poses. |

## 3. Before starting

The system requires ROS 2 Humble and the following devices and services:

- a camera publishing `sensor_msgs/msg/CompressedImage`;
- wheel odometry publishing `nav_msgs/msg/Odometry`;
- a robot base subscribing to `geometry_msgs/msg/Twist`;
- OpenCV with the `cv2.aruco` module;
- `rosbridge_server` only for the browser ROS LIVE mode.

Source ROS and build the package from the workspace root:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
colcon build --base-paths src --packages-select hitachi_navigation
source install/setup.bash
```

Run this in every terminal that starts ROS nodes:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
source install/setup.bash
```

For the normal system startup, launch the package nodes together:

```bash
ros2 launch hitachi_navigation system.launch.py
```

Start the camera driver and robot base/odometry separately first; those
hardware drivers are not included in this package. The launch file starts the
line and ArUco detectors, localizer, and line follower. The line follower
remains disabled until explicitly enabled.

To open the ROS LIVE dashboard as part of startup, start `rosbridge_server`
separately, then use:

```bash
ros2 launch hitachi_navigation system.launch.py open_dashboard:=true
```

Set `rosbridge_url:=ws://ROBOT_IP:9090` if the bridge is on another computer.
The Dashboard Start button waits for fresh camera and line-detector data and a
disabled line-follower state. The ROS enable service also rejects stale line
detector data. To customize hardware topics or camera calibration, pass launch
arguments such as `camera_topic:=...`, `odom_topic:=...`, `cmd_vel_topic:=...`,
`marker_size:=...`, and `camera_forward_offset:=...`.

## 4. Physical and configuration setup

Complete these checks before enabling autonomous motion:

1. Start the camera driver and confirm `/webcam/image/compressed` is publishing.
2. Verify that the marker size parameter matches the real printed marker size.
3. Confirm that the printed markers use the `DICT_4X4_50` dictionary.
4. Recalibrate the camera if it is not the Logitech C930e used by the default calibration.
5. Measure camera forward, left, yaw, and pitch offsets.
6. Edit `config/aruco_locations.csv` using the measured map origin and axes.
7. Confirm that the robot base subscribes to `/cmd_vel`, or configure another topic.
8. Keep the robot on a speed-limited test track until parameters are validated.

Example marker map format:

```csv
marker_id,x,y,yaw
22,0.00,0.45,0.0
23,0.42,0.45,0.0
24,0.86,0.45,0.0
25,1.33,0.45,0.0
0,1.71,0.45,0.0
```

The `yaw` value is in radians.

## 5. Yellow-line detector

Start the yellow-line detector:

```bash
ros2 run hitachi_navigation yellow_line_detector
```

The detector:

1. receives `/webcam/image/compressed`;
2. decodes the JPEG image;
3. converts the image from BGR to HSV;
4. applies a yellow HSV range and a lower-image ROI;
5. finds the yellow centroid;
6. calculates a normalized horizontal error from `-1` to `+1`;
7. calculates separate near-band and far-band errors;
8. publishes the debug image.

The current default settings are:

- HSV range: `[10, 80, 80]` to `[40, 255, 255]`;
- image ROI: rows `300` to `479` for a `640 x 480` image;
- near and far bands: `60` rows each.

The normalized error is:

```text
line_error = (yellow_centroid_x - image_center_x) / image_center_x
```

Negative error means the line is to the left. Positive error means the line is
to the right.

## 6. ArUco detector

Start the marker detector:

```bash
ros2 run hitachi_navigation aruco_detector
```

The detector:

1. scans compressed camera frames;
2. estimates the ArUco marker pose;
3. calculates marker distance;
4. publishes the nearest visible marker ID;
5. publishes the close-marker event once the marker enters the close range;
6. publishes an annotated debug image.

Example parameters:

```bash
ros2 run hitachi_navigation aruco_detector --ros-args \
  -p camera_topic:=/webcam/image/compressed \
  -p marker_size:=0.03 \
  -p close_distance:=0.20
```

`marker_size` is the real side length of the printed marker in meters.

## 7. Line follower

Start the line-following controller:

```bash
ros2 run hitachi_navigation line_follower_test
```

The node starts disabled and does not publish movement until explicitly enabled.
Enable it with:

```bash
ros2 service call /line_follower/set_enabled std_srvs/srv/SetBool "{data: true}"
```

Disable it with:

```bash
ros2 service call /line_follower/set_enabled std_srvs/srv/SetBool "{data: false}"
```

The enable service only succeeds when recent line-detector data is available.
The line follower control loop runs at approximately 30 Hz.

The controller:

1. approaches a nearby marker at low speed;
2. stops for the configured stop duration;
3. resumes line following after a marker cooldown;
4. detects line loss or a near/far centroid jump;
5. moves forward by a configured offset;
6. rotates for a configured duration and direction;
7. settles back onto the line.

Default turning direction is right:

```text
+ angular.z = left
- angular.z = right
```

To turn left on a different track, set:

```bash
-p default_corner_turn_direction:=1.0
```

Blind corner motion is timed and does not use odometry. Wheel slip or a different
camera mount may require retuning:

- `corner_forward_offset`;
- `corner_forward_speed`;
- `corner_rotation_speed`;
- `corner_rotation_target_deg`;
- `corner_settle_duration`.

## 8. Localizer

Start the localizer:

```bash
ros2 run hitachi_navigation robot_localizer
```

The localizer receives:

- `/odom`;
- `/aruco_id`;
- `/aruco_distance`;
- `/aruco_pose_camera`.

It reads known marker poses from `config/aruco_locations.csv`, converts each
detection into the robot and map frames, and publishes:

- `/robot_pose_map`;
- `/localized`;
- `/viz/localized_pose`;
- `/viz/odom_only_pose`;
- `/viz/known_markers`.

EKF mode is enabled by default:

```bash
ros2 run hitachi_navigation robot_localizer --ros-args \
  -p odom_topic:=/odom \
  -p use_ekf:=true \
  -p camera_pitch_deg:=25.0 \
  -p camera_forward_offset:=0.0 \
  -p camera_left_offset:=0.0 \
  -p camera_yaw_offset:=0.0
```

In EKF mode, odometry provides continuous prediction and accepted ArUco fixes
provide position corrections.

For hard-snap mode:

```bash
ros2 run hitachi_navigation robot_localizer --ros-args \
  -p use_ekf:=false
```

Hard-snap mode immediately aligns the map-to-odometry transform to every
accepted marker fix.

## 9. Localization validation

After starting `robot_localizer`, run:

```bash
ros2 run hitachi_navigation localization_validator
```

Place the robot at a measured location and enter:

```text
x y yaw_deg
```

Example:

```text
1.20 0.35 90
```

Use the same map origin and axes as `aruco_locations.csv`. The validator reports
position error, heading error, mean error, and maximum error.

## 10. Dashboard

Open the dashboard in offline simulation mode:

```bash
ros2 run hitachi_navigation open_dashboard
```

Open ROS LIVE mode:

```bash
ros2 run hitachi_navigation open_dashboard \
  --rosbridge ws://ROBOT_IP:9090
```

Override the dashboard's ROS topic names if necessary:

```bash
ros2 run hitachi_navigation open_dashboard \
  --rosbridge ws://192.168.1.20:9090 \
  --cmd-vel-topic /cmd_vel \
  --odom-topic /odom
```

SIM mode:

- is only a browser-side simulation;
- does not subscribe to real robot topics;
- does not publish `/cmd_vel`;
- is used to inspect the dashboard interface and simulation behavior.

ROS LIVE mode:

1. starts `rosbridge_server`;
2. connects the browser to port `9090`;
3. subscribes to live pose, odometry, line, marker, and camera topics;
4. enables Start, Pause, and Stop service controls;
5. enables gated manual control when the line follower is confirmed disabled.

The dashboard manual speed limits are:

- `0.10 m/s` linear;
- `0.25 rad/s` angular.

Release direction controls or lose browser focus to send a zero `Twist`.

## 11. Start rosbridge

Install rosbridge when needed:

```bash
sudo apt update
sudo apt install ros-humble-rosbridge-server
```

Start it on the ROS computer:

```bash
source /opt/ros/humble/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

If the browser runs on another computer, replace `ROBOT_IP` with the reachable
IP address of the ROS computer.

## 12. ROS diagnostics

Useful checks:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /hardware/line_error
ros2 topic echo /aruco_id
ros2 topic echo /aruco_distance
ros2 topic echo /robot_pose_map
ros2 topic echo /localized
ros2 topic echo /line_follower/enabled
ros2 topic hz /odom
```

Check a complete data path:

```text
Camera image
  -> /hardware/line_detected
  -> /hardware/line_error
  -> line follower
  -> /cmd_vel

Odometry + ArUco detection
  -> /robot_pose_map
  -> /localized
```

## 13. Micro-ROS serial robot base

For a base board that uses micro-ROS serial, start the serial agent:

```bash
ros2 run micro_ros_agent micro_ros_agent serial \
  --dev /dev/ttyUSB0 -b 115200
```

Check available serial devices:

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

## 14. Testing

Run the package tests:

```bash
cd ~/Final_project
source /opt/ros/humble/setup.bash
colcon test --base-paths src --packages-select hitachi_navigation
colcon test-result --verbose
```

The tests cover dashboard launcher behavior, topic and URL handling, and
line-follower enable/disable safety.

## 15. Shutdown procedure

Before ending a test:

1. disable the line follower;
2. verify `/line_follower/enabled` is false;
3. disarm manual controls in the dashboard;
4. confirm `/cmd_vel` publishes zero;
5. stop the dashboard if it is open;
6. stop nodes in the reverse order of startup;
7. keep the physical emergency-stop system available during all tests.

## 16. Troubleshooting

### Yellow line is not detected

- confirm `/webcam/image/compressed` is publishing;
- inspect `/hardware/yellow_line_debug/compressed`;
- tune the HSV range and ROI;
- reduce glare or reflections.

### ArUco marker is not detected

- verify the printed dictionary is `DICT_4X4_50`;
- verify `marker_size`;
- verify camera calibration;
- inspect `/aruco_debug_image/compressed`.

### The line-follower enable service fails

- confirm line data arrived within `detector_timeout`;
- inspect `/hardware/line_detected`;
- confirm the line detector and camera are running.

### Localization reports false

- confirm `/odom` is publishing;
- confirm `/aruco_pose_camera` and `/aruco_id` are fresh;
- verify marker distance is below `max_fix_distance`;
- verify camera pitch and mounting offsets;
- verify `config/aruco_locations.csv`.

### The dashboard cannot connect

- confirm `rosbridge_server` is running;
- confirm port `9090` is reachable;
- use `ws://ROBOT_IP:9090` when the browser is on another computer;
- check firewall rules and WebSocket access.

## 17. Safety rules

- Never allow multiple publishers to send `/cmd_vel` to the same robot.
- Never use the dashboard stop button as a hardware emergency stop.
- Releasing controls sends a zero Twist, not an immediate motor disconnect.
- Keep a human operator and a physical emergency-stop system available.
- Test in a clear area at low speed.
- Disable one controller before enabling another.
