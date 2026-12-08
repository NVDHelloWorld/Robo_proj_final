#!/usr/bin/python3
"""
Camera-LiDAR Sensor Fusion Node with 4-Way Spatial Awareness & Active Obstacle Navigation.

Features:
- Active curved obstacle avoidance: robot maneuvers forward along an arc around obstacles instead of getting stuck in place.
- Corridors cruising & visual scanning: moves through open lanes when searching for targets.
- 4-way LiDAR spatial sector monitoring (Front, Left, Right, Back).
- Emergency reverse escape when trapped in cul-de-sacs or corners.
- Dynamic side-obstacle centering in narrow passages.
- Metric ray-to-point Camera-LiDAR fusion for millimeter target tracking.
- Top-Right 4-Way Compass / Radar HUD overlay on camera stream.
"""

import threading
import numpy as np
import cv2
import rospy
import tf

from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, LaserScan, CameraInfo
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker


class CameraLidarFusion:
    def __init__(self):
        rospy.init_node('camera_lidar_fusion', anonymous=False)

        # -----------------------------
        # Load Parameters
        # -----------------------------
        self.image_topic = rospy.get_param('~topics/image', '/camera/rgb/image_raw')
        self.camera_info_topic = rospy.get_param('~topics/camera_info', '/camera/rgb/camera_info')
        self.scan_topic = rospy.get_param('~topics/scan', '/scan')
        self.cmd_vel_topic = rospy.get_param('~topics/cmd_vel', '/cmd_vel')
        self.debug_image_topic = rospy.get_param('~topics/debug_image', '/fusion/debug_image')
        self.marker_topic = rospy.get_param('~topics/target_marker', '/fusion/target_marker')

        self.base_frame = rospy.get_param('~frames/base_frame', 'base_footprint')
        self.camera_frame = rospy.get_param('~frames/camera_frame', 'camera_rgb_optical_frame')

        # Vision HSV Parameters
        self.lower_red1 = np.array(rospy.get_param('~vision/lower_red1', [0, 100, 100]), dtype=np.uint8)
        self.upper_red1 = np.array(rospy.get_param('~vision/upper_red1', [10, 255, 255]), dtype=np.uint8)
        self.lower_red2 = np.array(rospy.get_param('~vision/lower_red2', [160, 100, 100]), dtype=np.uint8)
        self.upper_red2 = np.array(rospy.get_param('~vision/upper_red2', [179, 255, 255]), dtype=np.uint8)
        self.min_contour_area = rospy.get_param('~vision/min_contour_area', 250)

        # Fusion tolerance (meters)
        self.ray_tolerance_m = rospy.get_param('~lidar_fusion/ray_tolerance_m', 0.20)

        # Motion & Velocity Parameters
        self.forward_speed = rospy.get_param('~motion/forward_speed', 0.15)
        self.evasive_speed = rospy.get_param('~motion/evasive_speed', 0.08)
        self.reverse_speed = rospy.get_param('~motion/reverse_speed', 0.10)
        self.turn_speed = rospy.get_param('~motion/turn_speed', 0.40)
        self.search_turn_speed = rospy.get_param('~motion/search_turn_speed', 0.25)

        # Calibrated 4-Way Distance Thresholds (meters)
        self.front_threshold = rospy.get_param('~motion/front_threshold', 0.55)
        self.front_emergency = rospy.get_param('~motion/front_emergency_threshold', 0.25)
        self.side_threshold = rospy.get_param('~motion/side_threshold', 0.35)
        self.side_danger = rospy.get_param('~motion/side_danger_threshold', 0.25)
        self.back_threshold = rospy.get_param('~motion/back_threshold', 0.30)
        self.target_stop_distance = rospy.get_param('~motion/target_stop_distance', 0.55)
        self.search_if_lost = rospy.get_param('~motion/search_if_lost', True)

        # -----------------------------
        # Internal State & Synchronization
        # -----------------------------
        self.bridge = CvBridge()
        self.tf_listener = tf.TransformListener()
        self.lock = threading.Lock()

        self.fx = 530.46694
        self.fy = 530.46694
        self.cx = 320.5
        self.cy = 240.5

        # Visual Detection State
        self.target_detected = False
        self.camera_origin_base = None
        self.camera_ray_dir_base = None
        self.target_bearing = None
        self.last_seen_bearing = 0.0
        self.last_detection_time = rospy.Time(0)
        self.detection_persistence_sec = 0.5

        # Fused Target State
        self.fused_target_pos = None
        self.target_distance = float('inf')
        self.is_goal_reached = False

        # 4-Way Sector Distances
        self.sector_distances = {
            'front': float('inf'),
            'left': float('inf'),
            'right': float('inf'),
            'back': float('inf')
        }

        # Sensor Data
        self.scan = None
        self.latest_cv_image = None
        self.last_scan_time = None
        self.target_bbox = None
        self.target_center = None

        # -----------------------------
        # Publishers and Subscribers
        # -----------------------------
        self.cmd_pub = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=10)
        self.debug_img_pub = rospy.Publisher(self.debug_image_topic, Image, queue_size=1)
        self.marker_pub = rospy.Publisher(self.marker_topic, Marker, queue_size=5)

        self.image_sub = rospy.Subscriber(
            self.image_topic, Image, self.image_callback, queue_size=1, buff_size=2**24
        )
        self.camera_info_sub = rospy.Subscriber(
            self.camera_info_topic, CameraInfo, self.camera_info_callback, queue_size=1
        )
        self.scan_sub = rospy.Subscriber(
            self.scan_topic, LaserScan, self.scan_callback, queue_size=1
        )

        self.timer = rospy.Timer(rospy.Duration(0.1), self.control_loop)
        rospy.on_shutdown(self.shutdown)

        rospy.loginfo("Active Navigation Camera-LiDAR Fusion Node initialized.")

    def camera_info_callback(self, msg):
        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError:
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask1 = cv2.inRange(hsv, self.lower_red1, self.upper_red1)
        mask2 = cv2.inRange(hsv, self.lower_red2, self.upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected = False
        cam_origin_base = None
        cam_ray_dir_base = None
        bearing = None
        bbox = None
        center = None

        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > self.min_contour_area:
                M = cv2.moments(largest)
                if M['m00'] > 0:
                    u = M['m10'] / M['m00']
                    v = M['m01'] / M['m00']
                    center = (int(u), int(v))
                    bbox = cv2.boundingRect(largest)

                    ray_camera = np.array([
                        (u - self.cx) / self.fx,
                        (v - self.cy) / self.fy,
                        1.0
                    ])

                    cam_origin_base, cam_ray_dir_base, bearing = self.compute_base_ray(ray_camera)
                    if cam_origin_base is not None and cam_ray_dir_base is not None:
                        detected = True

        with self.lock:
            self.latest_cv_image = frame
            self.target_bbox = bbox
            self.target_center = center
            if detected:
                self.target_detected = True
                self.camera_origin_base = cam_origin_base
                self.camera_ray_dir_base = cam_ray_dir_base
                self.target_bearing = bearing
                self.last_seen_bearing = bearing
                self.last_detection_time = rospy.Time.now()
            else:
                if (rospy.Time.now() - self.last_detection_time).to_sec() > self.detection_persistence_sec:
                    self.target_detected = False
                    self.camera_origin_base = None
                    self.camera_ray_dir_base = None
                    self.target_bearing = None

    def compute_base_ray(self, ray_camera):
        try:
            self.tf_listener.waitForTransform(
                self.base_frame, self.camera_frame, rospy.Time(0), rospy.Duration(0.08)
            )
            translation, rotation = self.tf_listener.lookupTransform(
                self.base_frame, self.camera_frame, rospy.Time(0)
            )

            cam_origin_2d = np.array([translation[0], translation[1]])
            rot_matrix = tf.transformations.quaternion_matrix(rotation)[:3, :3]
            ray_base = np.dot(rot_matrix, ray_camera)

            ray_len_2d = np.hypot(ray_base[0], ray_base[1])
            if ray_len_2d < 1e-4:
                return None, None, None

            cam_ray_dir_2d = np.array([ray_base[0] / ray_len_2d, ray_base[1] / ray_len_2d])
            bearing = np.arctan2(cam_ray_dir_2d[1], cam_ray_dir_2d[0])

            return cam_origin_2d, cam_ray_dir_2d, bearing
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            return None, None, None

    def scan_callback(self, msg):
        with self.lock:
            self.scan = msg
            self.last_scan_time = rospy.Time.now()

    def compute_4way_sectors(self, scan):
        front_dists = []
        left_dists = []
        right_dists = []
        back_dists = []

        for i, dist in enumerate(scan.ranges):
            if not np.isfinite(dist) or dist < scan.range_min or dist > scan.range_max:
                continue

            angle = (scan.angle_min + i * scan.angle_increment + np.pi) % (2 * np.pi) - np.pi

            if -np.deg2rad(30) <= angle <= np.deg2rad(30):
                front_dists.append(dist)
            elif np.deg2rad(30) < angle <= np.deg2rad(120):
                left_dists.append(dist)
            elif -np.deg2rad(120) <= angle < -np.deg2rad(30):
                right_dists.append(dist)
            else:
                back_dists.append(dist)

        return {
            'front': min(front_dists) if front_dists else scan.range_max,
            'left': min(left_dists) if left_dists else scan.range_max,
            'right': min(right_dists) if right_dists else scan.range_max,
            'back': min(back_dists) if back_dists else scan.range_max
        }

    def fuse_camera_lidar(self, scan, cam_origin, cam_dir):
        lidar_x = 0.0
        lidar_y = 0.0
        try:
            trans, _ = self.tf_listener.lookupTransform(self.base_frame, scan.header.frame_id, rospy.Time(0))
            lidar_x = trans[0]
            lidar_y = trans[1]
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            pass

        candidates = []

        for i, r in enumerate(scan.ranges):
            if not np.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue

            angle = scan.angle_min + i * scan.angle_increment
            px = lidar_x + r * np.cos(angle)
            py = lidar_y + r * np.sin(angle)

            vx = px - cam_origin[0]
            vy = py - cam_origin[1]

            dist_along_ray = vx * cam_dir[0] + vy * cam_dir[1]
            if dist_along_ray <= 0.05:
                continue

            ortho_dist = abs(vx * cam_dir[1] - vy * cam_dir[0])

            if ortho_dist <= self.ray_tolerance_m:
                dist_from_robot = np.hypot(px, py)
                candidates.append((dist_from_robot, px, py))

        if not candidates:
            return None, float('inf'), None

        candidates.sort(key=lambda item: item[0])
        best_dist, best_x, best_y = candidates[0]
        best_bearing = np.arctan2(best_y, best_x)

        return (best_x, best_y), best_dist, best_bearing

    def get_status_color(self, dist, threshold, danger_threshold):
        if dist < danger_threshold:
            return (0, 0, 255)
        elif dist < threshold:
            return (0, 215, 255)
        else:
            return (0, 255, 0)

    def publish_visualizations(self, state_text, target_dist, target_bearing, fused_pos, sectors):
        with self.lock:
            frame = None if self.latest_cv_image is None else self.latest_cv_image.copy()
            detected = self.target_detected
            bbox = self.target_bbox
            center = self.target_center

        if frame is not None and self.debug_img_pub.get_num_connections() > 0:
            h, w = frame.shape[:2]

            # 1. Target Bounding Box
            if detected and bbox is not None:
                x, y, bw, bh = bbox
                cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
                if center is not None:
                    cv2.circle(frame, center, 5, (0, 0, 255), -1)

                dist_str = f"{target_dist:.2f}m" if np.isfinite(target_dist) else "N/A"
                bear_deg = np.rad2deg(target_bearing) if target_bearing is not None else 0.0
                cv2.putText(frame, f"Target: {dist_str} | {bear_deg:+.1f} deg",
                            (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

            # 2. 4-Way Compass / Radar HUD (Top-Right)
            radar_w = 200
            radar_h = 100
            rx = w - radar_w - 10
            ry = 10
            cv2.rectangle(frame, (rx, ry), (rx + radar_w, ry + radar_h), (20, 20, 20), -1)
            cv2.rectangle(frame, (rx, ry), (rx + radar_w, ry + radar_h), (80, 80, 80), 1)

            c_f = self.get_status_color(sectors['front'], self.front_threshold, self.front_emergency)
            c_l = self.get_status_color(sectors['left'], self.side_threshold, self.side_danger)
            c_r = self.get_status_color(sectors['right'], self.side_threshold, self.side_danger)
            c_b = self.get_status_color(sectors['back'], self.back_threshold, self.front_emergency)

            f_str = f"F: {sectors['front']:.2f}m"
            l_str = f"L: {sectors['left']:.2f}m"
            r_str = f"R: {sectors['right']:.2f}m"
            b_str = f"B: {sectors['back']:.2f}m"

            cv2.putText(frame, f_str, (rx + 60, ry + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c_f, 2)
            cv2.putText(frame, l_str, (rx + 8, ry + 55), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c_l, 2)
            cv2.putText(frame, r_str, (rx + 115, ry + 55), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c_r, 2)
            cv2.putText(frame, b_str, (rx + 60, ry + 88), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c_b, 2)

            cx_rad = rx + radar_w // 2
            cy_rad = ry + radar_h // 2
            cv2.circle(frame, (cx_rad, cy_rad), 6, (255, 255, 255), -1)

            # 3. Bottom Status Banner
            cv2.rectangle(frame, (0, h - 35), (w, h), (20, 20, 20), -1)
            cv2.putText(frame, f"State: {state_text}", (12, h - 11),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 2)

            try:
                self.debug_img_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding="bgr8"))
            except CvBridgeError:
                pass

        # 4. RViz 3D Marker
        if fused_pos is not None:
            marker = Marker()
            marker.header.frame_id = self.base_frame
            marker.header.stamp = rospy.Time.now()
            marker.ns = "fusion_target"
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = fused_pos[0]
            marker.pose.position.y = fused_pos[1]
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.28
            marker.scale.y = 0.28
            marker.scale.z = 0.28

            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 0.85
            marker.lifetime = rospy.Duration(0.3)
            self.marker_pub.publish(marker)

    def control_loop(self, event):
        cmd = Twist()
        state = "INITIALIZING"

        with self.lock:
            scan = self.scan
            detected = self.target_detected
            cam_origin = self.camera_origin_base
            cam_dir = self.camera_ray_dir_base
            bearing_cam = self.target_bearing
            last_scan_time = self.last_scan_time

        if scan is None or last_scan_time is None or (rospy.Time.now() - last_scan_time).to_sec() > 1.5:
            self.cmd_pub.publish(cmd)
            self.publish_visualizations("WAITING FOR LIDAR", float('inf'), None, None, self.sector_distances)
            return

        # 1. 4-Way Clearances
        sectors = self.compute_4way_sectors(scan)
        with self.lock:
            self.sector_distances = sectors

        front_dist = sectors['front']
        left_dist = sectors['left']
        right_dist = sectors['right']
        back_dist = sectors['back']

        # 2. Geometric Sensor Fusion
        fused_pos = None
        target_dist = float('inf')
        target_bearing = bearing_cam

        if detected and cam_origin is not None and cam_dir is not None:
            fused_pos, target_dist, fused_bearing = self.fuse_camera_lidar(scan, cam_origin, cam_dir)
            if fused_bearing is not None:
                target_bearing = fused_bearing

        with self.lock:
            self.fused_target_pos = fused_pos
            self.target_distance = target_dist

        target_in_front = (
            detected
            and target_bearing is not None
            and abs(target_bearing) <= np.deg2rad(28)
            and np.isfinite(target_dist)
            and abs(front_dist - target_dist) < 0.22
        )

        front_blocked = (front_dist < self.front_threshold) and not target_in_front

        # -----------------------------
        # Active 4-Way Decision & Motion Control
        # -----------------------------

        # CASE 1: Imminent Front Collision (< front_emergency)
        if front_dist < self.front_emergency and not target_in_front:
            if back_dist > self.back_threshold:
                state = "EMERGENCY: BACKING UP"
                cmd.linear.x = -self.reverse_speed
                cmd.angular.z = -0.15 if left_dist < right_dist else 0.15
            else:
                state = "EMERGENCY: PIVOTING (BACK BLOCKED)"
                cmd.linear.x = 0.0
                cmd.angular.z = self.turn_speed if left_dist >= right_dist else -self.turn_speed
            rospy.logwarn_throttle(1.0, f"Critical front obstacle ({front_dist:.2f}m). Maneuvering.")

        # CASE 2: Front Path Blocked by Untracked Obstacle (Active Curving Maneuver)
        elif front_blocked:
            if left_dist >= self.side_threshold and left_dist >= right_dist:
                state = "FRONT BLOCKED: CURVING LEFT"
                cmd.linear.x = self.evasive_speed  # MOVE FORWARD WHILE TURNING
                cmd.angular.z = self.turn_speed

            elif right_dist >= self.side_threshold:
                state = "FRONT BLOCKED: CURVING RIGHT"
                cmd.linear.x = self.evasive_speed  # MOVE FORWARD WHILE TURNING
                cmd.angular.z = -self.turn_speed

            else:
                # Left and Right both too tight to curve forward
                if back_dist > self.back_threshold:
                    state = "TRAPPED: REVERSING OUT"
                    cmd.linear.x = -self.reverse_speed
                    cmd.angular.z = 0.15 if left_dist >= right_dist else -0.15
                else:
                    state = "BOXED IN: PIVOTING IN PLACE"
                    cmd.linear.x = 0.0
                    cmd.angular.z = self.turn_speed if left_dist >= right_dist else -self.turn_speed
            rospy.loginfo_throttle(1.0, f"Obstacle: Front={front_dist:.2f}m | Left={left_dist:.2f}m | Right={right_dist:.2f}m")

        # CASE 3: Target in Sight with Clear Path
        elif detected and target_bearing is not None and np.isfinite(target_dist):
            dist_error = target_dist - self.target_stop_distance

            if dist_error <= 0.0 or (self.is_goal_reached and dist_error < 0.12):
                self.is_goal_reached = True
                state = "TARGET REACHED"
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                rospy.loginfo_throttle(2.0, f"Target reached at {target_dist:.2f}m! Holding.")
            else:
                self.is_goal_reached = False
                state = "TRACKING TARGET"

                cmd.angular.z = np.clip(1.8 * target_bearing, -self.turn_speed, self.turn_speed)

                speed_scale = np.clip(dist_error / 0.80, 0.20, 1.0)
                heading_factor = max(0.0, np.cos(target_bearing))
                cmd.linear.x = self.forward_speed * speed_scale * heading_factor
                cmd.linear.x = max(cmd.linear.x, 0.04)

                # Dynamic side obstacle repulsion and centering
                if left_dist < self.side_danger and right_dist < self.side_danger:
                    cmd.angular.z += 0.25 * (right_dist - left_dist)
                elif left_dist < self.side_danger:
                    cmd.angular.z -= 0.15
                elif right_dist < self.side_danger:
                    cmd.angular.z += 0.15

                rospy.loginfo_throttle(1.0,
                    f"Tracking: bearing={np.rad2deg(target_bearing):+.1f} deg, "
                    f"dist={target_dist:.2f}m, speed={cmd.linear.x:.2f}m/s"
                )

        # CASE 4: Target Not in Sight (Autonomous Search & Exploration)
        else:
            self.is_goal_reached = False
            if front_dist > self.front_threshold:
                # Open lane ahead: Cruise forward while scanning!
                state = "EXPLORING: CRUISING FORWARD"
                cmd.linear.x = self.forward_speed
                # Gentle visual sweep
                cmd.angular.z = 0.18 * np.sin(rospy.Time.now().to_sec() * 1.5)
                # Keep centered between left and right walls/pillars
                if left_dist < self.side_danger:
                    cmd.angular.z -= 0.15
                elif right_dist < self.side_danger:
                    cmd.angular.z += 0.15
            else:
                # Obstacle ahead during search: curve away smoothly!
                if left_dist >= right_dist and left_dist > self.side_threshold:
                    state = "EXPLORING: CURVING LEFT"
                    cmd.linear.x = self.evasive_speed
                    cmd.angular.z = self.turn_speed
                elif right_dist > self.side_threshold:
                    state = "EXPLORING: CURVING RIGHT"
                    cmd.linear.x = self.evasive_speed
                    cmd.angular.z = -self.turn_speed
                else:
                    state = "EXPLORING: PIVOTING"
                    cmd.linear.x = 0.0
                    cmd.angular.z = self.turn_speed if left_dist >= right_dist else -self.turn_speed

        self.cmd_pub.publish(cmd)
        self.publish_visualizations(state, target_dist, target_bearing, fused_pos, sectors)

    def shutdown(self):
        self.cmd_pub.publish(Twist())
        rospy.loginfo("Camera-LiDAR fusion controller halted.")


if __name__ == '__main__':
    try:
        CameraLidarFusion()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
