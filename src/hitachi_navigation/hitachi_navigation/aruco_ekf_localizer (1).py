#!/usr/bin/env python3
"""Find the robot's position on the map: wheel odometry + ArUco markers + EKF.

    python3 aruco_ekf_localizer.py

Listens to   /odom               nav_msgs/Odometry          wheel encoders
             /aruco_id           std_msgs/Int32             marker in view
             /aruco_pose_camera  geometry_msgs/PoseStamped  marker seen by camera
Publishes    /robot_pose_map     geometry_msgs/Pose2D       x, y (m), theta (rad)
             /localized          std_msgs/Bool
             /viz/known_markers  visualization_msgs/MarkerArray

This node only calculates. It never moves the robot.
"""

import math
from collections import deque

import numpy as np

import rclpy
from geometry_msgs.msg import Pose2D, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Int32
from visualization_msgs.msg import Marker, MarkerArray

# ======================= CHANGE THESE FOR YOUR ROBOT =======================
# Where the camera sits, measured from the middle point between the two wheels.
CAMERA_FORWARD = 0.18   # metres in front of the big drive wheels' axle (measured)
CAMERA_LEFT = 0.00      # metres to the left of the middle (photo: within about 1 cm)
CAMERA_HEIGHT = 0.12    # metres from floor to lens (read from photo, +/- 1 cm)
CAMERA_TILT = 30.0      # degrees the camera looks downward (measured)

# ID: (x, y, angle). (0, 0) is the centre of the table, metres and degrees.
# The angle is where the marker's own right-hand side points:
# 0 = +X, 90 = +Y, 180 = -X, 270 = -Y.                        <-- CHECK ANGLES
MARKERS = {
    0: (0.950, -1.430, 180), 1: (0.000, -1.430, 180), 2: (-0.950, -1.430, 180),
    3: (-1.970, -0.950, 90), 4: (-1.970, 0.000, 90), 5: (-1.970, 0.940, 90),
    6: (-0.935, 1.350, 0), 7: (0.000, 1.350, 0), 8: (0.940, 1.350, 0),
    9: (1.990, 0.935, 270), 10: (1.990, 0.000, 270), 11: (1.990, -0.930, 270),
}
# ===========================================================================

ODOM_DISTANCE_ERROR = 0.05          # wheels are trusted to 5 % of distance
ODOM_TURN_ERROR = 0.08              # and to 8 % of each turn
MAX_MARKER_DISTANCE = 0.6           # ignore markers further away than this (m)
LOCALIZED_LIMIT = 0.10              # "localized" while uncertainty is below this (m)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b):
    """Start at pose a, then move by b (given in a's own frame)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1],
                     a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def between(a, b):
    """The movement that takes pose a to pose b, in a's own frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def floor_pose(x, y, degrees):
    a = math.radians(degrees)
    T = np.eye(4)
    T[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    T[:2, 3] = [x, y]
    return T


def camera_on_robot():
    a = math.radians(CAMERA_TILT)
    c, s = math.cos(a), math.sin(a)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ \
        np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    T[:3, 3] = [CAMERA_FORWARD, CAMERA_LEFT, CAMERA_HEIGHT]
    return T


def quaternion_matrix(q):
    n = math.sqrt(q.x**2 + q.y**2 + q.z**2 + q.w**2)
    if n < 1e-6:
        return None
    x, y, z, w = q.x / n, q.y / n, q.z / n, q.w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class PoseEKF:
    """State: x, y, heading. P holds how unsure we are about each."""

    def __init__(self, pose):
        self.x = np.array(pose, float)
        self.P = np.diag([0.05**2, 0.05**2, math.radians(5)**2])

    def predict(self, step):
        """Wheels: move the estimate, and become a little less sure."""
        c, s = math.cos(self.x[2]), math.sin(self.x[2])
        F = np.array([[1, 0, -s * step[0] - c * step[1]],
                      [0, 1, c * step[0] - s * step[1]], [0, 0, 1]])
        G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        dist = math.hypot(step[0], step[1])
        sd = np.array([ODOM_DISTANCE_ERROR * dist, 0.5 * ODOM_DISTANCE_ERROR * dist,
                       ODOM_TURN_ERROR * abs(step[2]) + 0.03 * dist])
        # Steps are tiny, so errors in a row add up (they are not independent)
        reach = max(dist / 0.3, abs(step[2]) / 0.5, 1e-9)
        Q = np.diag(sd**2 / min(reach, 1.0))
        self.x = compose(self.x, step)
        self.P = F @ self.P @ F.T + G @ Q @ G.T

    def correct(self, seen, distance):
        """Marker: pull the estimate toward the pose the camera calculated."""
        sd_xy = 0.02 + 0.03 * distance
        R = np.diag([sd_xy**2, sd_xy**2, math.radians(3 + 2 * distance)**2])
        diff = seen - self.x
        diff[2] = wrap(diff[2])
        S = self.P + R
        if diff @ np.linalg.solve(S, diff) > 16.3:   # impossible jump: reject
            return False
        K = self.P @ np.linalg.inv(S)                # how much to trust the marker
        self.x = self.x + K @ diff
        self.x[2] = wrap(self.x[2])
        A = np.eye(3) - K
        self.P = A @ self.P @ A.T + K @ R @ K.T
        # Never claim better than 1 cm / 1 degree
        self.P += np.diag(np.maximum(
            0, np.array([0.01**2, 0.01**2, math.radians(1)**2]) - np.diag(self.P)))
        return True

    def uncertainty(self):
        return math.sqrt(max(np.linalg.eigvalsh(self.P[:2, :2])))


class ArucoEkfLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_ekf_localizer')
        self.robot_from_camera = np.linalg.inv(camera_on_robot())
        self.ekf = None
        self.odom = None
        self.history = deque(maxlen=300)   # (time, odometry pose)
        self.marker_id, self.id_count, self.id_time = -1, 0, 0.0
        self.waiting = deque(maxlen=5)     # sightings used to start or restart
        self.rejected = {}                 # marker ID: rejections in a row
        self.last_warning = {}

        self.pose_pub = self.create_publisher(Pose2D, '/robot_pose_map', 10)
        self.ok_pub = self.create_publisher(Bool, '/localized', 10)
        self.map_pub = self.create_publisher(MarkerArray, '/viz/known_markers', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Int32, '/aruco_id', self.on_id, 10)
        self.create_subscription(PoseStamped, '/aruco_pose_camera', self.on_marker, 10)
        self.create_timer(0.1, self.publish)
        self.create_timer(1.0, self.publish_map)
        self.get_logger().info('Waiting for /odom and a known marker')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def warn(self, text, key):
        """Same warning at most every 3 seconds."""
        if self.now() - self.last_warning.get(key, -9.0) > 3.0:
            self.last_warning[key] = self.now()
            self.get_logger().warn(text)

    def on_odom(self, m):
        R = quaternion_matrix(m.pose.pose.orientation)
        if R is None:
            return
        p = m.pose.pose.position
        pose = np.array([p.x, p.y, math.atan2(R[1, 0], R[0, 0])])
        if self.odom is not None:
            step = between(self.odom, pose)
            if math.hypot(step[0], step[1]) > 0.5:
                self.warn('Odometry jumped (was it reset?). Starting again', 'jump')
                self.ekf = None
                self.waiting.clear()
                self.history.clear()
            elif self.ekf:
                self.ekf.predict(step)
        self.odom = pose
        self.history.append((self.now(), pose))

    def on_id(self, m):
        self.id_count = self.id_count + 1 if m.data == self.marker_id else 1
        self.marker_id = int(m.data)
        self.id_time = self.now()

    def on_marker(self, m):
        # The pose message has no ID, so only use it with a fresh, steady ID.
        if self.odom is None or self.id_count < 2 or self.now() - self.id_time > 0.3:
            return
        if self.marker_id not in MARKERS:
            self.warn(f'Marker {self.marker_id} is not in the MARKERS table', 'id')
            return
        R = quaternion_matrix(m.pose.orientation)
        if R is None:
            return
        camera_marker = np.eye(4)
        camera_marker[:3, :3] = R
        p = m.pose.position
        camera_marker[:3, 3] = [p.x, p.y, p.z]
        distance = float(np.linalg.norm(camera_marker[:3, 3]))
        if not 0.05 < distance < MAX_MARKER_DISTANCE:
            return

        # map->marker, then back marker->camera, then back camera->robot
        T = floor_pose(*MARKERS[self.marker_id]) @ np.linalg.inv(camera_marker) \
            @ self.robot_from_camera
        lean = math.degrees(math.acos(max(-1.0, min(1.0, T[2, 2]))))
        if abs(T[2, 3]) > 0.10 or lean > 12:
            self.warn(
                f'Marker {self.marker_id} ignored: it puts the robot '
                f'{T[2, 3] * 100:.0f} cm off the floor, leaning {lean:.0f} degrees. '
                'Check camera height, tilt, calibration and marker size', 'floor')
            return
        seen = np.array([T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])])
        seen = compose(seen, self.moved_since(m.header.stamp))
        self.use(seen, distance)

    def moved_since(self, stamp):
        """The picture is slightly old: add the movement made since then."""
        t = stamp.sec + stamp.nanosec * 1e-9
        if not self.history or not 0 <= self.now() - t < 1.0:
            return np.zeros(3)
        old = min(self.history, key=lambda h: abs(h[0] - t))[1]
        return between(old, self.odom)

    def use(self, seen, distance):
        if self.ekf and self.ekf.correct(seen, distance):
            self.rejected.clear()
            self.waiting.clear()
            return
        if self.ekf:
            self.rejected[self.marker_id] = self.rejected.get(self.marker_id, 0) + 1
            self.warn(f'Marker {self.marker_id} disagrees with the estimate, ignored. '
                      'Check its position and angle in MARKERS', 'reject')
            # One marker may be entered wrongly. Restart only when two different
            # markers say the estimate is wrong, with none agreeing in between.
            if sum(n >= 10 for n in self.rejected.values()) < 2:
                return
        # Start (or restart) only after five sightings that agree. Store them
        # relative to odometry so this also works while driving.
        self.waiting.append((seen, self.odom.copy(), self.marker_id))
        if len(self.waiting) < 5 or len({w[2] for w in self.waiting}) > 1:
            return
        poses = [compose(s, between(o, self.odom)) for s, o, _ in self.waiting]
        middle = np.median([q[:2] for q in poses], axis=0)
        angle = math.atan2(sum(math.sin(q[2]) for q in poses),
                           sum(math.cos(q[2]) for q in poses))
        if all(math.hypot(*(q[:2] - middle)) < 0.10
               and abs(wrap(q[2] - angle)) < math.radians(10) for q in poses):
            self.ekf = PoseEKF([middle[0], middle[1], angle])
            self.rejected.clear()
            self.waiting.clear()
            self.get_logger().info(
                f'Localized from marker {self.marker_id}: x {middle[0]:.2f}, '
                f'y {middle[1]:.2f}, angle {math.degrees(angle):.0f}')

    def publish(self):
        ok = bool(self.ekf and self.ekf.uncertainty() < LOCALIZED_LIMIT)
        self.ok_pub.publish(Bool(data=ok))
        if self.ekf:
            x, y, theta = (float(v) for v in self.ekf.x)
            self.pose_pub.publish(Pose2D(x=x, y=y, theta=theta))

    def publish_map(self):
        if self.count_publishers('/robot_pose_map') > 1:
            self.warn('Another node also publishes /robot_pose_map. Run only one', 'two')
        array = MarkerArray()
        for i, (x, y, degrees) in MARKERS.items():
            k = Marker()
            k.header.frame_id = 'map'
            k.ns, k.id, k.type, k.action = 'aruco', i, Marker.CUBE, Marker.ADD
            k.pose.position.x, k.pose.position.y = float(x), float(y)
            k.pose.orientation.z = math.sin(math.radians(degrees) / 2)
            k.pose.orientation.w = math.cos(math.radians(degrees) / 2)
            k.scale.x, k.scale.y, k.scale.z = 0.1, 0.1, 0.01
            k.color.r = k.color.g = k.color.b = k.color.a = 1.0
            array.markers.append(k)
        self.map_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoEkfLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
