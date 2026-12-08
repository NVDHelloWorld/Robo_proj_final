# Camera-LiDAR Sensor Fusion Workspace (`robot_fusion_ws`)

A ROS Noetic workspace implementing real-time multi-modal **Camera + 360° Planar LiDAR sensor fusion** with full **4-Way Spatial Awareness (Front, Left, Right, Back)** for target tracking, corridor centering, dead-end trap escape, and multi-obstacle avoidance using a TurtleBot3 Waffle in Gazebo.

---

## 4-Way Spatial Sensing & Reactive Navigation

The 360-degree LiDAR scan is segmented into four continuous directional sectors:

```
                      FRONT [-30° to +30°]
                               ^
                               |
    LEFT [+30° to +120°]  <-- ROBOT -->  RIGHT [-120° to -30°]
                               |
                               v
                     BACK [|angle| >= 120°]
```

### Motion Decision Matrix

| Situation | Spatial Detection | Robot Reaction |
|---|---|---|
| **Imminent Front Collision** | `Front < 0.35m` (and `Back > 0.40m`) | **Reverses backward** smoothly while angling away from closest obstacle |
| **Path Blocked (Left Clear)** | `Front < 0.75m`, `Left >= Right` & `Left > 0.50m` | **Turns Left** to bypass obstacle |
| **Path Blocked (Right Clear)** | `Front < 0.75m`, `Right > Left` & `Right > 0.50m` | **Turns Right** to bypass obstacle |
| **Corner / Cul-de-Sac Trap** | `Front`, `Left`, and `Right` all restricted | **Checks Back clearance**: reverses out of the dead end |
| **Narrow Corridor / Hallway** | Both `Left` and `Right` are close | **Dynamic Centering**: steers toward midpoint between left and right walls |
| **Clear Path to Target** | Target detected with clear line of sight | **Proportional Tracking**: steers smoothly and decelerates toward $0.60\text{ m}$ stop |
| **Autonomous Search** | Target not in visual field | **Sweeps in place** toward last seen direction while continuously dodging 4-way hazards |

---

## Multi-Obstacle Simulation Environment

The simulation environment automatically spawns multiple obstacles in the arena:

* **Target:** Red Cube at $(1.5, 0.0)$
* **Obstacle Left (`obs_cylinder_left`):** Cylinder at $(-0.8, +0.65)$
* **Obstacle Right (`obs_box_right`):** Box at $(-0.6, -0.65)$
* **Obstacle Front-Center (`obs_cylinder_center`):** Cylinder directly blocking direct line of sight at $(0.3, +0.05)$
* **Obstacle Rear (`obs_box_rear`):** Box behind robot at $(-2.8, 0.0)$ for testing rear-clearance reverse logic

---

## Visual 4-Way Radar HUD

On the `/fusion/debug_image` topic (visible in RViz and `rqt_image_view`), a real-time HUD displays:

* **Top-Right 4-Way Radar Widget:**
  * `F: 1.25m` (Front sector distance)
  * `L: 0.85m` (Left sector distance)
  * `R: 0.42m` (Right sector distance)
  * `B: 2.10m` (Back sector distance)
  * **Color Coded:** Green = Clear ($>0.75\text{m}$), Yellow = Caution ($0.35\text{–}0.75\text{m}$), Red = Blocked ($<0.35\text{m}$).
* **Target Bounding Box:** Centroid dot, estimated metric distance, and bearing angle.
* **Bottom Status Banner:** Current operating mode (`TRACKING TARGET`, `FRONT BLOCKED: TURNING LEFT`, `EMERGENCY: BACKING UP`, etc.).

---

## How to Run

```bash
# 1. Deactivate conda base to ensure ROS uses system Python
conda deactivate

# 2. Source environment
source /opt/ros/noetic/setup.bash
source ~/robot_fusion_ws/devel/setup.bash
export TURTLEBOT3_MODEL=waffle

# 3. Master Bringup (Gazebo + Target + Multi-Obstacles + Fusion + RViz)
roslaunch robot_sensor_fusion bringup.launch
```

*(To run without multiple obstacles, pass `multi_obstacle:=false`)*.
