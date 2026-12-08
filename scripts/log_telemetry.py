#!/usr/bin/env python3
import rospy
import csv
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header

# ---------- GLOBALS ----------
log_file = "/home/navdeep/robot_fusion_ws/final_data/telemetry_log.csv"
fields = ["time","x","y","theta","lin_vel","ang_vel","target_dist","min_front","min_left","min_right","min_back"]

# ---------- CALLBACKS ----------
def odom_cb(msg):
    global latest_odom
    latest_odom = msg

def scan_cb(msg):
    # store the latest laser scan
    global latest_scan
    latest_scan = msg

# ---------- MAIN ----------
if __name__ == "__main__":
    rospy.init_node("log_telemetry")
    rospy.Subscriber("/odom", Odometry, odom_cb)
    rospy.Subscriber("/scan", LaserScan, scan_cb)

    # make sure the output folder exists
    import os
    os.makedirs(os.path.dirname(log_file), exist_ok=True)

    with open(log_file, "w", newline="") as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow(fields)

        rate = rospy.Rate(10)  # 10 Hz
        while not rospy.is_shutdown():
            if not (latest_odom and latest_scan):
                rate.sleep()
                continue

            # --- extract odometry ---
            pos = latest_odom.pose.pose.position
            ori = latest_odom.pose.pose.orientation
            # yaw from quaternion (tf transformations)
            import tf
            euler = tf.transformations.euler_from_quaternion(
                [ori.x, ori.y, ori.z, ori.w])
            yaw = euler[2]

            # --- laser scan minima per sector ---
            ranges = latest_scan.ranges
            # assuming 360° scan, 1° per index
            front  = min(ranges[350:360] + ranges[0:10])
            left   = min(ranges[80:100])
            right  = min(ranges[260:280])
            back   = min(ranges[170:190])

            # --- target distance (published by fusion node) ---
            try:
                target_dist = rospy.wait_for_message(
                    "/fusion/target_distance", std_msgs.msg.Float32, timeout=0.1).data
            except rospy.ROSException:
                target_dist = float('nan')

            row = [
                rospy.Time.now().to_sec(),
                pos.x, pos.y, yaw,
                latest_odom.twist.twist.linear.x,
                latest_odom.twist.twist.angular.z,
                target_dist,
                front, left, right, back
            ]
            writer.writerow(row)
            rate.sleep()
