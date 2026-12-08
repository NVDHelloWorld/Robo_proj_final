#!/usr/bin/env python3
"""Telemetry logger – records odometry + laser sectors to CSV at 10 Hz."""
import os, csv, math
import rospy
import tf as tf_mod
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

LOG_FILE = os.path.expanduser("~/robot_fusion_ws/final_data/telemetry_log.csv")
FIELDS = ["time","x","y","theta","lin_vel","ang_vel",
          "target_dist","min_front","min_left","min_right","min_back"]

latest_odom = None
latest_scan = None

def odom_cb(msg):
    global latest_odom
    latest_odom = msg

def scan_cb(msg):
    global latest_scan
    latest_scan = msg

def sector_min(ranges, start, end):
    """Return the minimum range in the slice [start, end), handling wrap."""
    n = len(ranges)
    vals = []
    for i in range(start, end):
        r = ranges[i % n]
        if math.isfinite(r) and r > 0.05:
            vals.append(r)
    return min(vals) if vals else float('inf')

if __name__ == "__main__":
    rospy.init_node("log_telemetry")
    rospy.Subscriber("/odom", Odometry, odom_cb)
    rospy.Subscriber("/scan", LaserScan, scan_cb)

    os.makedirs(os.path.dirname(LOG_FILE), exist_ok=True)

    with open(LOG_FILE, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            if latest_odom is None or latest_scan is None:
                rate.sleep()
                continue

            pos = latest_odom.pose.pose.position
            ori = latest_odom.pose.pose.orientation
            _, _, yaw = tf_mod.transformations.euler_from_quaternion(
                [ori.x, ori.y, ori.z, ori.w])

            ranges = latest_scan.ranges
            n = len(ranges)
            # TurtleBot3 has 360 rays, index 0 = front
            front = sector_min(ranges, n-20, n+20)        # ±20°
            left  = sector_min(ranges, 70, 110)            # 70°-110°
            right = sector_min(ranges, 250, 290)           # 250°-290°
            back  = sector_min(ranges, 160, 200)           # 160°-200°

            # Try to get target distance published by the fusion node
            try:
                td = rospy.wait_for_message("/fusion/target_distance",
                                            Float32, timeout=0.05)
                target_dist = td.data
            except Exception:
                target_dist = float('nan')

            writer.writerow([
                rospy.Time.now().to_sec(),
                pos.x, pos.y, yaw,
                latest_odom.twist.twist.linear.x,
                latest_odom.twist.twist.angular.z,
                target_dist,
                front, left, right, back
            ])
            f.flush()
            rate.sleep()

    rospy.loginfo("Telemetry logger finished. CSV at: %s", LOG_FILE)
