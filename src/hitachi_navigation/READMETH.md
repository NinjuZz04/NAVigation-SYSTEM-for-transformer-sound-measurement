# คู่มือระบบ Hitachi Navigation (ภาษาไทย)

เอกสารนี้อธิบายการทำงานทั้งหมดของแพ็กเกจ `hitachi_navigation` บน ROS 2
Humble เพื่อให้สามารถติดตั้ง สร้าง ควบคุม ตรวจสอบ และแก้ปัญหาระบบได้ครบวงจร

## 1. ภาพรวมระบบ

ระบบเป็นแพ็กเกจนำทางและตรวจสอบหุ่นยนต์เคลื่อนที่ โดยรับภาพจากกล้องมาใช้
ตรวจจับเส้นสีเหลืองและป้าย ArUco จากนั้นควบคุมความเร็วให้หุ่นยนต์เดินตามเส้น
หยุด ณ ป้าย ทำมุม 90 องศา และประมาณตำแหน่งหุ่นยนต์ในแผนที่

ส่วนประกอบหลัก:

| ส่วนประกอบ | หน้าที่ |
|---|---|
| `yellow_line_detector` | ถอดรหัสภาพ JPEG ที่บีบอัด ตรวจจับเส้นเหลืองด้วย HSV และเผยแพร่ค่าเส้นกับภาพ debug |
| `aruco_detector` | ตรวจจับ ArUco dictionary `DICT_4X4_50`, ประมาณระยะและท่าของป้าย และส่งพิกัดป้ายเทียบกล้อง |
| `robot_localizer` | รวม odometry กับตำแหน่งป้ายที่รู้ล่วงหน้าเพื่อประมาณ pose `(x, y, yaw)` ในระบบพิกัด `map` |
| `pose_ekf.py` | ตัวกรอง Extended Kalman Filter แบบ 2D สำหรับโหมด EKF |
| `marker_geometry.py` | แปลง pose ระหว่างเฟรมกล้อง, ฐานหุ่นยนต์ และแผนที่ |
| `line_follower_test` | ควบคุมเส้นตาม เส้นหาย มุมป้าย และสถานะเปิด/ปิดด้วย service |
| `localization_validator` | เปรียบเทียบ pose ที่แพ็กเกจประมาณกับค่าจุดจริงที่วัดด้วยตนเอง |
| `gui.html` / `gui_launcher.py` | หน้าจอ dashboard แบบจำลองและ ROS LIVE ผ่าน rosbridge |

ระบบไม่ได้บังคับให้เปิดทุก node ทุกครั้ง ตัวเลือก node ให้สอดคล้องกับงาน:

- สำหรับเดินตามเส้น: กล้อง, `yellow_line_detector`, `line_follower_test`
- สำหรับหยุด/ตรวจสอบป้าย: เพิ่ม `aruco_detector`
- สำหรับ localization: กล้อง, `aruco_detector`, odometry และ `robot_localizer`
- สำหรับควบคุมพร้อมภาพและ telemetry: rosbridge กับ dashboard

## 2. สภาพแวดล้อมและการติดตั้ง

รองรับ ROS 2 Humble บน Ubuntu 22.04 มี dependency หลักดังนี้:

- `rclpy`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `std_srvs`
- `visualization_msgs`, `ament_index_python`, NumPy
- Python OpenCV ที่มีโมดูล `cv2.aruco`
- กล้องที่ส่ง `sensor_msgs/msg/CompressedImage`
- `rosbridge_server` สำหรับโหมด ROS LIVE จากเว็บเบราว์เซอร์

ติดตั้ง ROS bridge และ dependency ที่ประกาศในแพ็กเกจ:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-rosbridge-server
cd ~/Final_project
rosdep install --from-paths src --ignore-src -r -y
```

ตรวจสอบ OpenCV ArUco:

```bash
python3 -c "import cv2; print(hasattr(cv2, 'aruco'))"
```

ผลต้องเป็น `True` ห้ามใช้ OpenCV build ที่ไม่มี `cv2.aruco`

## 3. บันทึกและแหล่งข้อมูลภายนอก

แหล่งข้อมูลสำคัญ:

- กล้อง: `/webcam/image/compressed`
- Odometry: `/odom` หรือ topic ที่กำหนดผ่านพารามิเตอร์
- โค้ดตัวควบคุม line follower: `line_follower_test.py`
- โค้ด localizer และ EKF: `robot_localizer.py`, `pose_ekf.py`
- พิกัดป้ายในแผนที่: `config/aruco_locations.csv`
- เอกสารอ้างอิงโครงการ: `Application_of_QR_Code_for_Localization_and_Naviga.pdf`

ไฟล์ marker map ปัจจุบันมีรูปแบบ:

```csv
marker_id,x,y,yaw
22,0.00,0.45,0.0
23,0.42,0.45,0.0
24,0.86,0.45,0.0
25,1.33,0.45,0.0
0,1.71,0.45,0.0
```

`yaw` หน่วยเรเดียนและใช้ทิศทางแกน `+x` ของป้ายเทียบกับแกน `+x` ของแผนที่
เมื่อแก้ marker map ต้องใช้ origin และแกนเดียวกันกับจุด ground truth

## 4. Build และใช้งาน

โปรเจกต์มีโฟลเดอร์ workspace ที่รากดังนี้:

```text
~/Final_project/
├── src/hitachi_navigation/    แพ็กเกจ ROS
├── build/
├── install/
└── log/
```

บิลด์และ source overlay:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
colcon list --base-paths src
colcon build --base-paths src --packages-select hitachi_navigation
source install/setup.bash
ros2 pkg prefix hitachi_navigation
```

ควรเห็น `hitachi_navigation` จาก `colcon list` และ build สำเร็จโดยไม่มีผลบิลด์ค้าง
แต่ละ terminal ที่จะรัน node ต้อง source ROS และ overlay:

```bash
source /opt/ros/humble/setup.bash
cd ~/Final_project
source install/setup.bash
```

## 5. ขั้นตอนเตรียมอุปกรณ์

1. เริ่ม camera driver แล้วยืนยันว่า ROS มี topic `/webcam/image/compressed`
2. ยืนยันขนาด marker จริงและตั้ง `marker_size` ให้ตรงเสมอ
3. ถ้าไม่ใช่กล้อง Logitech C930e ต้อง calibrate กล้องใหม่
4. วัดตำแหน่งป้ายในแผนที่และแก้ไข `aruco_locations.csv`
5. วัด `camera_forward_offset`, `camera_left_offset`, `camera_yaw_offset` และ camera pitch
6. ยืนยันว่า base ของหุ่นยนต์รับคำสั่งที่ `/cmd_vel` หรือปรับ `cmd_vel_topic`

สำหรับตัวอย่าง micro-ROS serial agent ของบอร์ดฝั่งหุ่นยนต์:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

สัญลักษณ์ `ttyUSB0` อาจเปลี่ยนไป ควรตรวจอุปกรณ์ที่เชื่อมต่อ:

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

คำสั่งนี้เป็นตัวอย่างสำหรับ base board ที่เชื่อมต่อด้วย micro-ROS serial
ผู้ใช้ต้องติดตั้งและเปิด `micro_ros_agent` บนคอมพิวเตอร์หรือบอร์ดที่เชื่อมต่อกับ USB
หากอุปกรณ์ใช้การเชื่อมต่อแบบอื่น ให้ใช้วิธีและ topic ที่ตรงกับ base
ของหุ่นยนต์แทน

## 6. การทำงานของแต่ละ Node

### 6.1 `yellow_line_detector`

เริ่ม node:

```bash
ros2 run hitachi_navigation yellow_line_detector
```

Node นี้:

1. รับภาพบีบอัด `/webcam/image/compressed`
2. ถอดรหัสเป็นภาพ OpenCV และแปลงจาก BGR เป็น HSV
3. ใช้ ROI แถว `300` ถึง `479` สำหรับภาพ 640x480 ค่าเริ่มต้น
4. กรองสีเหลืองด้วยช่วง HSV `[10,80,80]` ถึง `[40,255,255]`
5. ทำ erosion และ dilation เพื่อเก็บรายละเอียดเส้น
6. หาจุดเซนทรอยด์และเส้นขอบภายใน ROI
7. คำนวณ normalized error จาก `-1` ถึง `+1`

สูตรเชิงแนวคิด:

```text
line_error = (ตำแหน่ง centroid แนวนอน - จุดกึ่งกลางภาพ)
             / จุดกึ่งกลางภาพแนวนอน
```

สัญญาณติดลบ หมายถึงเส้นอยู่ซ้าย หรือขึ้นกับแกนและ convention ของกล้อง
สัญญาณบวก หมายถึงเส้นอยู่ขวา

นอกจากนี้ยังแบ่ง ROI เป็น near band และ far band แต่ละ 60 แถว
เพื่อเปรียบเทียบ centroid ระหว่างบรรทัดใกล้และไกล ซึ่งช่วยแยกมุมฉากจากเส้นโค้ง
หาก band ไม่มีสีเหลืองจะเก็บค่า error ล่าสุดไว้ แต่เผยแพร่ `*_detected=False`
ดังนั้นระบบควบคุมแยกได้ว่าไม่มีข้อมูลจริงหรือเพียงข้อมูลมี noise

### 6.2 `aruco_detector`

เริ่ม node:

```bash
ros2 run hitachi_navigation aruco_detector
```

Node นี้:

1. ตรวจจับ marker โดยใช้ OpenCV ArUco dictionary `DICT_4X4_50`
2. ประมาณ rotation/translation ของ marker เทียบเฟรมกล้อง
3. คำนวณระยะ Euclidean จาก `tvec`
4. เลือก marker ที่อยู่ใกล้ที่สุดหนึ่งตัวต่อ frame
5. แปลง rotation matrix เป็น quaternion
6. เผยแพร่ตำแหน่งและภาพ debug
7. ส่ง close event ครั้งเดียวเมื่อเข้ารัศมี close distance

ค่าพารามิเตอร์ตัวอย่าง:

```bash
ros2 run hitachi_navigation aruco_detector --ros-args \
  -p camera_topic:=/webcam/image/compressed \
  -p marker_size:=0.03 \
  -p close_distance:=0.20
```

ค่า `marker_size` เป็นขนาดจริงด้านข้างของ marker หน่วยเมตร ไม่ใช่ขนาดวงเล็บหรือภาพที่พิมพ์
ค่า calibration เริ่มต้นเป็นกล้อง Logitech C930e หากใช้กล้องอื่นต้องปรับ matrix และ distortion

### 6.3 `robot_localizer`

เริ่ม node:

```bash
ros2 run hitachi_navigation robot_localizer
```

Node รับ `/odom`, `/aruco_id`, `/aruco_pose_camera`, `/aruco_distance`
และอ่านตำแหน่ง marker จาก CSV แล้วเผยแพร่ `/robot_pose_map`

กระบวนการทำงาน:

1. แปลง pose จาก camera optical frame ไป base frame ด้วย camera pitch และ mounting offset
2. ตรวจสอบว่าป้ายมี normal ชี้ขึ้นพอหรือไม่
3. ตรวจระยะภายใน `max_fix_distance` และอายุ detection ภายใน `max_fix_age`
4. ถ้า ID อยู่ใน marker map คำนวณ pose หุ่นยนต์จากตำแหน่ง marker ที่รู้
5. คำนวณ hard bound และ innovation gate เพื่อตัด fix ที่ผิดปกติ
6. ในโหมด EKF ใช้ odometry เป็น prediction และ marker เป็น correction
7. ในโหมด hard snap คำนวณ offset ระหว่าง odom กับ map
8. เผยแพร่ `/robot_pose_map` และ `/localized`

โหมด EKF เป็นค่าเริ่มต้น:

```bash
ros2 run hitachi_navigation robot_localizer --ros-args \
  -p odom_topic:=/odom \
  -p use_ekf:=true \
  -p camera_pitch_deg:=25.0 \
  -p camera_forward_offset:=0.0 \
  -p camera_left_offset:=0.0
```

EKF คำนวณ pose estimate จาก:

- odometry increment: ทำ prediction และเพิ่ม covariance ตามระยะ/มุม/เวลา
- marker fix: คำนวณ correction และลด covariance
- detection distance: ยิ่ง marker ไกล noise measurement จะยิ่งมาก
- innovation gate: reject fix ที่ขัดกับสถานะที่อาจเกิดได้ทางสถิติ
- Joseph covariance update: รักษา covariance ให้สมมาตรและบวกสัมประสิทธิ์

หาก `use_ekf:=false` ระบบจะเป็น hard-snap mode:

- marker แต่ละตัวปรับ map-to-odom offset ทันที
- odometry ถูกแปลงกลับด้วย offset นั้นต่อเนื่อง
- `/localized` เป็นจริงในช่วง `localized_timeout` หลังพบป้ายล่าสุด

Localizer ยังสามารถ survey marker ที่ไม่อยู่ใน CSV โดยดูตำแหน่ง marker จาก
pose หุ่นยนต์ที่เชื่อถือได้ หาก `/localized=true`
ผลจะถูกรายงานเป็นบรรทัด `marker_id,x,y,yaw` พร้อมจำนวน sample สำหรับนำไปคัดลอกใน CSV

### 6.4 `line_follower_test`

เริ่ม node:

```bash
ros2 run hitachi_navigation line_follower_test
```

Node เริ่มต้นในสถานะ `following_enabled=false`
ต้องเปิดผ่าน service หรือ dashboard ก่อนจะปล่อย `/cmd_vel`

```bash
ros2 service call /line_follower/set_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /line_follower/set_enabled std_srvs/srv/SetBool "{data: false}"
```

เมื่อขอเปิด Node จะตรวจว่าได้รับข้อมูลจากตัวตรวจจับเส้นเมื่อไม่เกิน `detector_timeout`
(ค่าเริ่มต้น 0.6 วินาที) หากข้อมูล stale จะตอบ `success=false`

ลูปควบคุมทำงาน 30 Hz โดยให้ความสำคัญตามลำดับ:

1. ข้ามไป marker center
2. หยุดตรวจ marker
3. watchdog ของตัวตรวจจับเส้น
4. หมุนผ่านมุมด้วย motion timed
5. settle หลังหมุนมุม
6. line visible และ marker visible
7. line lost และ recovery

การขับตามเส้นใช้ PI controller:

```text
angular = -(Kp * error + Ki * integral_error)
```

- ค่าเริ่มต้น `Kp=0.50`
- ค่าเริ่มต้น `Ki=0.08`
- `deadband=0.015`
- `integral_limit=0.30`
- angular slew-rate จำกัด `0.08 rad/s ต่อ tick`

ความเร็วเชิงเส้นลดลงอย่างต่อเนื่องตามขนาด error เพื่อป้องกันการกระโดด
แต่เมื่อเห็น marker ระบบลดความเร็วเป็น `marker_approach_speed`

#### การจัดการ marker

- `aruco_close_id` เกิดเมื่อ marker อยู่ใกล้กว่า 0.20 เมตร
- Node ขับตรงไปข้างหน้าแบบเวลาเป็นระยะ `marker_center_distance=0.335 m`
- จากนั้นหยุดเพื่อตรวจสอบเป็นเวลา `stop_duration=4.0 s`
- ป้ายทุก ID มีพฤติกรรมเดียวกัน
- หลังหยุดจบจะยับยั้งการตรวจมุมชั่วคราวเพื่อลด false corner

#### การจัดการมุม

ระบบมีวิธีตรวจมุมหลายแบบ:

- เส้นหายทั้ง ROI และผ่าน debounce `line_loss_timeout`
- near/far centroid แตกต่างเกิน threshold
- ความกว้างเส้นเพิ่มเกิน threshold

เมื่อยืนยันมุม Node ทำลำดับ motion แบบ duration โดยไม่ต้อง odometry:

1. ขับตรงด้วย `corner_forward_speed` ตาม `corner_forward_duration`
2. หมุนด้วย `corner_rotation_speed` และทิศตาม `default_corner_turn_direction`
3. หมุนตาม `corner_rotation_duration`
4. มี safety timeout และหยุดถ้าเกิน `corner_rotation_max_duration`
5. settle บนเส้นด้วยความเร็วช้าระยะหนึ่ง

ค่าเริ่มต้น `corner_turn_direction=-1.0` หมายถึงหันขวาตาม convention angular.z
หาก track ทำมุมซ้ายต้องเปลี่ยนเป็น `1.0`

การหมุนหมดเวลากว่านั้นเป็นท่าทางแบบ timed motion
ถ้ารูปทรง track เปลี่ยนหรือล้อหนืดไม่เท่ากันอาจต้อง calibrate duration ใหม่

### 6.5 `localization_validator`

เริ่มหลัง `robot_localizer`:

```bash
ros2 run hitachi_navigation localization_validator
```

วางหุ่นยนต์ตามจุดจริงที่วัดไว้และป้อน:

```text
x y yaw_deg
```

ตัวอย่าง:

```text
1.20 0.35 90
```

Node ทำ rolling average ของ `/robot_pose_map` และเปรียบเทียบ ground truth
โดยหา:

- position error แบบ Euclidean
- heading error แบบห่อมุม `-180` ถึง `180`
- mean และ maximum error หลังตรวจหลายจุด

ใช้ origin และทิศแกนเดียวกับ `aruco_locations.csv`
หากเริ่มต้นด้วยแผนที่ไม่ตรงกันค่าความคลาดเคลื่อนทุกจุดอาจดูแตกต่าง

### 6.6 dashboard

เปิด dashboard โหมดปกติ/Simulator:

```bash
ros2 run hitachi_navigation open_dashboard
```

เปิด ROS LIVE โดยตรง:

```bash
ros2 run hitachi_navigation open_dashboard \
  --rosbridge ws://ROBOT_IP:9090
```

ระบุ topic อื่นได้:

```bash
ros2 run hitachi_navigation open_dashboard \
  --rosbridge ws://192.168.1.20:9090 \
  --cmd-vel-topic /robot/cmd_vel \
  --odom-topic /robot/odom
```

หน้า dashboard มี:

- โหมด SIM สำหรับแสดงจำลองเดิม โดยไม่ส่งคำสั่งไปหุ่นยนต์จริง
- โหมด ROS LIVE สำหรับ pose, odometry, line, marker และภาพกล้อง
- แผนที่ pose และ trajectory ที่ได้รับสด
- ROS TOPICS สำหรับดู topic และ service รายละเอียด
- Start/Pause/Stop สำหรับ line follower
- Arm manual เพื่อขับด้วยปุ่มลูกศรหรือ `W A S D`
- กำหนดขนาดเครื่องแปลงไฟฟ้าด้วยความยาวและความกว้าง ตั้งแต่ `0.1` เมตร; รองรับค่าต่ำกว่า `2` เมตร

Manual drive จำกัด:

- linear speed `0.10 m/s`
- angular speed `0.25 rad/s`

เมื่อปล่อยปุ่ม ปิดหน้าเว็บ หรือเปลี่ยน focus dashboard จะส่ง Twist ศูนย์

ข้อบังคับ:
- ต้องมีสถานะ disabled ของ line follower ที่สดก่อนเปิด manual
- ต้องกด `Arm manual`
- ห้ามให้ line follower และ manual publisher ส่ง `/cmd_vel` พร้อมกัน

#### SIM และ ROS LIVE ต่างกันอย่างไร

**SIM** เป็นการแสดงผลจำลองที่ทำงานอยู่ภายในหน้าเว็บ ใช้ดูหน้าตา dashboard,
แผนที่ และการเคลื่อนไหวตัวอย่างได้โดยไม่ต้องเชื่อม ROS หรือหุ่นยนต์จริง
โหมดนี้ไม่เชื่อมต่อหรือ subscribe กล้องของหุ่นยนต์ จึงไม่มีภาพ live
จากกล้องจริง; ภาพและสถานะในโหมดนี้เป็นข้อมูลจำลอง ไม่ใช่ telemetry
จากอุปกรณ์ และปุ่มควบคุมใน SIM ไม่ส่งคำสั่ง `/cmd_vel` ไปยังหุ่นยนต์

**ROS LIVE** เชื่อมหน้าเว็บกับ ROS 2 ผ่าน rosbridge WebSocket:

1. ROS nodes และ driver บนอุปกรณ์จริงทำงานและเผยแพร่ข้อมูล เช่น กล้อง,
   line detector, ArUco detector, odometry และ pose
2. `rosbridge_server` รับส่งข้อมูล ROS ผ่าน WebSocket (ปกติพอร์ต `9090`)
   จากนั้น dashboard subscribe ข้อมูล pose, odometry, line, marker,
   สถานะ line follower และภาพ debug เพื่อแสดงผลตามข้อมูลที่ได้รับจริง
   ภาพกล้องจริงและภาพ debug จะแสดงเมื่ออยู่ใน ROS LIVE และมี topic ภาพส่งเข้ามา
3. ปุ่ม Start/Pause/Stop เรียก service
   `/line_follower/set_enabled` เพื่อเปิดหรือปิด `line_follower_test`;
   การกด Start จะทำงานได้เมื่อมีสถานะ follower ล่าสุดและ node ตอบรับ
4. Manual drive เป็นอีกทางเลือกในการส่ง `Twist` ไปยัง topic ที่กำหนด
   (ค่าเริ่มต้น `/cmd_vel`) ไม่ใช่การควบคุมจำลอง ต้องเชื่อมต่อ bridge,
   ได้รับสถานะ follower ล่าสุดที่ระบุว่าปิดอยู่ และกด `Arm manual` ก่อน
   จึงจะใช้ปุ่มหรือ `W A S D` ได้

#### ขั้นตอนใช้งานแต่ละโหมด

**ทดลอง dashboard โดยไม่ขับหุ่นยนต์**

```bash
ros2 run hitachi_navigation open_dashboard
```

หน้าเว็บเริ่มที่ `SIM` เมื่อยังไม่ได้ระบุ `--rosbridge`
ใช้โหมดนี้ตรวจการแสดงผลและทดลองส่วนจำลองเท่านั้น

**เชื่อมต่อและใช้งาน ROS LIVE**

1. บนเครื่อง ROS ให้ source ROS และ workspace แล้วเปิดอุปกรณ์และ node
   ที่ต้องใช้ เช่น camera driver, `yellow_line_detector`,
   `aruco_detector` และ `line_follower_test`
2. เปิด rosbridge ใน terminal อีกหน้าต่าง:

   ```bash
   source /opt/ros/humble/setup.bash
   ros2 launch rosbridge_server rosbridge_websocket_launch.xml
   ```

3. เปิด dashboard โดยระบุ IP ของเครื่องที่รัน rosbridge:

   ```bash
   ros2 run hitachi_navigation open_dashboard \
     --rosbridge ws://ROBOT_IP:9090
   ```

   หาก dashboard รันบนเครื่องเดียวกับ rosbridge ใช้ `ws://localhost:9090`
   ได้ ตรวจสอบให้ browser เข้าถึงพอร์ตนี้ผ่านเครือข่ายและ firewall
4. ยืนยันว่าปุ่มโหมดแสดง `ROS LIVE` และสถานะเชื่อมต่อเป็น connected
   เปิด `ROS TOPICS` เพื่อตรวจว่าข้อมูลที่ต้องใช้เข้ามาล่าสุด
   การเห็น connected หมายถึงเชื่อม WebSocket ได้ แต่ไม่ได้ยืนยันว่า
   sensor หรือ ROS node ทุกตัวพร้อมทำงาน
5. หากจะใช้ line follower ให้ตรวจบริเวณรอบหุ่นยนต์ก่อน แล้วกด Start
   หากจะขับแบบ manual ให้ปิด line follower และรอให้ dashboard
   แสดงสถานะ disabled ก่อน จากนั้นกด `Arm manual`

เมื่อสลับจาก ROS LIVE กลับ SIM ระบบจะไม่ยอมให้สลับขณะยังเชื่อมต่ออยู่
และ line follower ยังเปิดใช้งาน ให้กด Stop/Pause ก่อนและรอจนยืนยันสถานะปิด
แล้วจึงสลับโหมดได้ การหลุดจาก rosbridge จะแสดงสถานะ disconnected
และ dashboard จะพยายามเชื่อมต่อใหม่ ทั้งนี้ SIM และปุ่มหยุดในหน้าเว็บ
ไม่ใช่ emergency stop; ต้องมีระบบหยุดฉุกเฉินฮาร์ดแวร์พร้อมใช้งานเสมอ

หน้าเว็บโหลด ROSLIB จาก jsDelivr CDN ต้องมีอินเทอร์เน็ต
และ browser ต้องเข้าถึง WebSocket ที่ host/port `9090`

## 7. Topic และ Service ทั้งหมด

| ชื่อ | ชนิด | ผู้ส่ง/ผู้รับ | หน้าที่ |
|---|---|---|---|
| `/webcam/image/compressed` | `CompressedImage` | กล้อง -> detectors | ภาพอินพุต |
| `/hardware/line_detected` | `Bool` | line detector -> follower | พบเส้นหรือไม่ |
| `/hardware/line_error` | `Float32` | line detector -> follower | normalized line position |
| `/hardware/line_width` | `Float32` | line detector -> follower | ความกว้างเส้นเป็น pixels |
| `/hardware/line_y_position` | `Float32` | line detector -> follower/dashboard | ตำแหน่ง centroid แนวตั้ง |
| `/hardware/line_near_error`, `/hardware/line_far_error` | `Float32` | line detector -> follower | centroid near/far band |
| `/hardware/line_near_detected`, `/hardware/line_far_detected` | `Bool` | line detector -> follower | แสดงว่าแต่ละ band มีเส้นใน frame นี้ |
| `/hardware/yellow_line_debug/compressed` | `CompressedImage` | line detector -> dashboard | ภาพ annotate |
| `/aruco_id` | `Int32` | ArUco detector -> localizer/follower | ID ที่ใกล้ที่สุด |
| `/aruco_distance` | `Float32` | ArUco detector -> localizer/follower | ระยะ marker เมตร |
| `/aruco_close_id` | `Int32` | ArUco detector -> follower | ป้ายเข้ารัศมีหยุด |
| `/aruco_visible` | `Bool` | ArUco detector -> follower | ป้ายมองเห็น |
| `/aruco_pose_camera` | `PoseStamped` | ArUco detector -> localizer | pose ของ marker เทียบกล้อง |
| `/aruco_debug_image/compressed` | `CompressedImage` | ArUco detector -> dashboard | ภาพ annotate |
| `/odom` | `Odometry` | base -> localizer/dashboard | odometry ดิบ |
| `/robot_pose_map` | `Pose2D` | localizer -> dashboard/validator | pose ที่ประมาณใน map |
| `/localized` | `Bool` | localizer -> dashboard | pose ยังเชื่อถือได้ |
| `/viz/localized_pose` | `Odometry` | localizer -> RViz | pose EKF/hard-snap |
| `/viz/odom_only_pose` | `Odometry` | localizer -> RViz | odometry ไม่แก้ |
| `/viz/known_markers` | `MarkerArray` | localizer -> RViz | ตำแหน่ง marker จาก CSV |
| `/line_follower/enabled` | `Bool` | follower -> dashboard | heartbeat สถานะเปิด/ปิด |
| `/line_follower/set_enabled` | `SetBool` | dashboard/CLI -> follower | เปิดหรือปิด follower |
| `/cmd_vel` | `Twist` | follower/dashboard -> base | คำสั่งความเร็ว |

`/cmd_vel` และ odometry topic สามารถเปลี่ยนได้ผ่านพารามิเตอร์/argument
อย่าให้ publisher หลายตัวส่งความเร็วไปยัง base อันเดียวพร้อมกัน

## 8. Data Flow แบบรวม

```text
Camera driver
  -> /webcam/image/compressed
       -> yellow_line_detector -> /hardware/line_* -> line_follower_test
       -> aruco_detector       -> /aruco_*        -> line_follower_test
                                                -> robot_localizer

/odom -> robot_localizer -> /robot_pose_map
                         -> /localized
                         -> /viz/*

line_follower_test/dashboard manual -> /cmd_vel -> robot base

rosbridge_server -> ROS LIVE dashboard
```

## 9. การทดสอบ

รันชุดทดสอบ:

```bash
cd ~/Final_project
source /opt/ros/humble/setup.bash
colcon test --base-paths src --packages-select hitachi_navigation
colcon test-result --verbose
```

ชุดทดสอบตรวจ:

- copyright และ flake8/PEP257
- dashboard launcher topic/URL handling
- ความปลอดภัยของ line follower ในเรื่อง enable/disable และ stale detector

สามารถดูผลแบบสรุป:

```bash
colcon test-result --base-paths src
```

ตรวจ node และ topic ที่ runtime:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /robot_pose_map
ros2 topic hz /odom
ros2 topic echo /line_follower/enabled
```

## 10. เกณฑ์ calibration ที่แนะนำ

1. ตั้ง HSV ให้เห็นเส้นเหลืองชัดและไม่จับพื้นหรือแสงอื่น
2. วัด `marker_size` ของป้ายจริง
3. calibrate กล้องอีกครั้งถ้าเปลี่ยนอุปกรณ์
4. วัด camera pitch และ camera offsets
5. วัดตำแหน่งป้ายจาก map origin ครั้งละจุด
6. ตรวจ pose โดยใช้ `localization_validator`
7. ตรวจการออกมุมในพื้นที่ปลอดภัยก่อนปรับ speed/duration
8. บันทึกพารามิเตอร์ที่ใช้งานจริงทั้งหมดก่อนทดสอบนาน

## 11. ข้อควรระวังด้านความปลอดภัย

- `Pause` และ `Stop` ใน dashboard ส่ง service ปิดทั้งคู่ ไม่มี emergency stop จริง
- Manual stop คือ `Twist` ศูนย์ ไม่ใช่ระบบหยุดฉุกเฉินฮาร์ดแวร์
- ต้องติดตั้ง emergency stop ของหุ่นยนต์และห้ามขึ้นเป็นอิสระขณะทดสอบ
- ห้ามรันหลาย node ที่ publish `/cmd_vel` พร้อมกัน
- ห้ามปล่อยให้ dashboard และ line follower เป็นตัวควบคุมพร้อมกันโดยไม่ล็อก state
- ตรวจ radius รอบหุ่นยนต์ทุกครั้งก่อนเปิด line follower
- เมื่อเขียนโรบอทให้ทำการทดสอบในพื้นที่จำกัดความเร็วและควบคุมผู้ช่วยที่ปิดได้ทันที

## 12. Troubleshooting

### rosbridge พบ Package not found

ตรวจ:

```bash
source /opt/ros/humble/setup.bash
ros2 pkg prefix rosbridge_server
```

ถ้าติดตั้งไม่สำเร็จ:

```bash
sudo apt-get update -o Acquire::http::No-Cache=true \
  -o Acquire::https::No-Cache=true
apt-cache policy ros-humble-rosbridge-server
sudo apt install ros-humble-rosbridge-server
```

หากรายชื่อ package แสดง 404 ให้ refresh repository หรือรอแพ็กเกจสะท้อน
repository จริง หลีกเลี่ยงการใช้ fallback ที่เงียบ

### เปิด dashboard แล้วหาตัว ROS ไม่เจอ

- ตรวจ rosbridge เปิดบน host และ port `9090`
- ตรวจ firewall และ address ที่ browser เข้าถึงได้
- ใช้ `ws://ROBOT_IP:9090` ไม่ใช่ `localhost` หาก browser อยู่เครื่องอื่น
- ตรวจ ROSLIB โหลดสำเร็จและ browser เข้าถึงอินเทอร์เน็ตได้

### ไม่พบเส้นเหลือง

- ตรวจ `/webcam/image/compressed`
- ตรวจ ROI และ HSV
- ลดผลแสงสะท้อนหรือปรับสี threshold
- ดู `/hardware/yellow_line_debug/compressed`

### ไม่พบ ArUco

- ตรวจขนาด marker และ dictionary
- ตรวจว่าใช้ `DICT_4X4_50`
- ยืนยันกล้องที่ calibrate
- ดู `/aruco_debug_image/compressed`
- ตรวจ OpenCV มี `cv2.aruco`

### เปิด line follower แล้ว service ล้มเหลว

- ตรวจว่ามีข้อมูลจาก line detector ภายใน 0.6 วินาที
- ตรวจ node ยังคงรัน
- ตรวจ topic `/hardware/line_detected`
- ตรวจกล้องและ debug image

### `/localized=false`

- ตรวจ `/odom` และ `/aruco_pose_camera`
- ตรวจระยะ marker ไม่เกิน `max_fix_distance`
- ตรวจ camera pitch และ mounting offsets
- ตรวจ `aruco_locations.csv`
- ตรวจว่า marker normal ไม่ถูก flip และ fix ไม่โดน reject

### RViz ไม่เห็นข้อมูล

- Fixed Frame ตั้งเป็น `map`
- marker array frame เป็น `map`
- ไม่มี TF tree จึงกำหนด Fixed Frame ด้วยชื่อ `map` เอง
- ไม่ได้รอ transform สำหรับ visualization topics เหล่านี้
