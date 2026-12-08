# Data Collection Guide for Final Project Report & Presentation

To prepare the final IEEE conference report and final presentation, you will need quantitative telemetry, trajectory logs, and visual evidence from your simulation trials.

Follow this guide to collect and record all required data.

---

## 1. Automated ROS Bag Recording

Run this command in a separate terminal while executing your simulation trial. It records the robot's motion, sensor readings, and perception outputs:

```bash
conda deactivate
source /opt/ros/noetic/setup.bash
source ~/robot_fusion_ws/devel/setup.bash
mkdir -p ~/robot_fusion_ws/data

# Record 30-60 seconds of a complete navigation trial
rosbag record -O ~/robot_fusion_ws/data/fusion_trial_01.bag \
  /cmd_vel \
  /odom \
  /scan \
  /tf \
  /tf_static \
  /fusion/target_marker
```

---

## 2. Telemetry Log Extractor Script

Run this lightweight Python script during a trial run to save a formatted CSV/table of real-time sensor fusion telemetry:

```bash
cat << 'EOF' > ~/robot_fusion_ws/scripts/log_telemetry.py
#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import csv, time

rospy.init_node('telemetry_logger')
csv_file = open('/home/navdeep/robot_fusion_ws/data/telemetry_log.csv', 'w', newline='')
writer = csv.writer(csv_file)
writer.writerow(['Sim_Time', 'Robot_X', 'Robot_Y', 'Linear_Vel_X', 'Angular_Vel_Z'])

def odom_cb(msg):
    t = msg.header.stamp.to_sec()
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
    vx = msg.twist.twist.linear.x
    wz = msg.twist.twist.angular.z
    writer.writerow([f"{t:.2f}", f"{x:.3f}", f"{y:.3f}", f"{vx:.2f}", f"{wz:.2f}"])

rospy.Subscriber('/odom', Odometry, odom_cb)
rospy.spin()
csv_file.close()
EOF
chmod +x ~/robot_fusion_ws/scripts/log_telemetry.py
```

Run it during a simulation run:
```bash
python3 ~/robot_fusion_ws/scripts/log_telemetry.py
```

---

## 3. Quantitative Metrics to Note

For each test scenario (run 5 to 10 trials), record:

1. **Avoidance Outcome:** Did the robot reach the red target successfully without touching any obstacles? (Yes / No)
2. **Minimum Obstacle Clearance ($d_{\min}$):** The lowest recorded LiDAR distance during the run (e.g., $0.28\text{ m}$).
3. **Time to Target ($T$):** Total seconds from spawn to `TARGET REACHED` halt.
4. **Trajectory Length ($L$):** Total physical distance traveled by the robot (computed from `/odom`).

---

## 4. Visual Screenshots Needed

Capture and save the following 3 high-resolution images:

1. **Gazebo Perspective View:** A 3D or top-down view showing the robot actively swerving around the corridor obstacle toward the red cube.
2. **RViz Complete Visualization:** A screenshot of RViz showing:
   * The TurtleBot3 3D model
   * The green LaserScan points (`/scan`)
   * The red target sphere marker (`/fusion/target_marker`)
   * The live camera feed with the 4-way radar HUD widget in the display pane.
3. **Camera HUD Snapshot:** A clear screenshot of the `/fusion/debug_image` showing the target bounding box and the top-right `F, L, R, B` radar values.

---

## 5. What to Send Me for the Final Report

Once you complete a run, simply share:
1. The **`telemetry_log.csv`** file (or snippet of numbers).
2. The **screenshots** from Gazebo and RViz.
3. The average **time**, **clearance**, and **success count** across your trials.

I will then format them directly into the IEEE final results section, generate comparative trajectory plots, and produce the final publication-ready report and presentation slides.
