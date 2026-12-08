# Camera–LiDAR Sensor Fusion for Autonomous Mobile Robot Navigation and Obstacle Avoidance in Gazebo
**Project Proposal & Progress Presentation**

---

## Slide 1: Title & Author Details
* **Title:** Camera–LiDAR Sensor Fusion Based Obstacle Avoidance for an Autonomous Mobile Robot in Gazebo
* **Author:** Navdeep Doriya
* **Roll Number:** M26MER005
* **Program:** M.Tech in Robotics (Individual Project)
* **Department:** Department of Mechanical Engineering
* **Institution:** Indian Institute of Technology Jodhpur (IIT Jodhpur)
* **Email:** m26mer005@iitj.ac.in
* **Academic Year:** 2026

> **Speaker Notes:**
> "Good morning, respected professors and committee members. Today I am presenting my M.Tech Robotics project proposal titled *Camera–LiDAR Sensor Fusion Based Obstacle Avoidance for an Autonomous Mobile Robot in Gazebo*. This work focuses on multi-modal perception, geometric sensor alignment, and reactive 4-way collision avoidance for differential-drive mobile robots."

---

## Slide 2: Project Motivation & Problem Statement
* **The Challenge:** Safe, real-time autonomous navigation in cluttered, unstructured, and GPS-denied environments.
* **Limitations of Single-Sensor Perception:**
  * **Monocular Camera Alone:** Provides rich semantic and chromatic classification (identifies what an object is and its color), but lacks direct metric depth and scale; vulnerable to illumination shifts.
  * **Planar LiDAR Alone:** Provides high-frequency, millimeter-precise 360° spatial ranges, but lacks semantic and color differentiation (cannot distinguish a red target cube from a concrete wall or pillar).
* **The Solution:** Heterogeneous sensor fusion combining monocular vision (for target detection and line-of-sight bearing) with planar 2D LiDAR (for spatial proximity and clearance mapping).

> **Speaker Notes:**
> "In autonomous mobile robotics, relying on a single sensor leads to operational blind spots. A camera detects color and shape but cannot accurately measure physical distance. Conversely, a 2D LiDAR accurately measures distances all around the robot but is color-blind. By fusing both sensors, we achieve both semantic awareness and accurate metric depth."

---

## Slide 3: Project Objectives & Scope
1. **Simulation Platform Setup:** Configure a physics-accurate simulation environment in Gazebo 11 integrated with ROS Noetic using the TurtleBot3 Waffle Pi platform.
2. **Visual Detection Pipeline:** Implement a real-time OpenCV pipeline for dual-band HSV segmentation, morphological cleaning, and 3D optical ray unprojection.
3. **Geometric Sensor Fusion:** Develop an orthogonal ray-to-point matching algorithm to correlate visual lines of sight with LiDAR scans, eliminating physical mounting parallax.
4. **4-Way Omnidirectional Awareness:** Segment the 360° laser scan into Front, Left, Right, and Back sectors to monitor environmental clearances in all directions.
5. **Reactive Motion Control:** Design a 10 Hz discrete-time finite-state controller that supports active curved evasion around obstacles, dead-end trap escape, and smooth target docking.
6. **Quantitative Benchmarking:** Validate navigation performance across multi-obstacle scenarios using rigorous metrics.

> **Speaker Notes:**
> "Our primary goals are to eliminate the physical mounting offset between the camera and LiDAR, implement 4-way spatial hazard monitoring, and develop an active curved avoidance controller that prevents the robot from freezing or colliding with adjacent obstacles."

---

## Slide 4: System Architecture & Data Flow
* **Platform:** TurtleBot3 Waffle Pi (Differential Drive, Forward RGB Camera, 360° Planar LDS-01 LiDAR).
* **Software Stack:** Ubuntu 20.04 LTS, ROS Noetic, Python 3, OpenCV 4, Gazebo 11.
* **Inter-Process ROS Topic Pipeline:**
  * `/camera/rgb/image_raw` (30 Hz, 640×480) $\rightarrow$ Image segmentation & centroid extraction.
  * `/camera/rgb/camera_info` $\rightarrow$ Pinhole intrinsic matrix $K (f_x, f_y, c_x, c_y)$.
  * `/tf` & `/tf_static` $\rightarrow$ Dynamic coordinate transform (`camera_optical_frame` to `base_footprint`).
  * `/scan` (5 Hz, 360 beams, $[0, 2\pi]$ rad) $\rightarrow$ 4-way sectoring & metric ray fusion.
  * `/cmd_vel` (10 Hz, `geometry_msgs/Twist`) $\rightarrow$ Motor velocity commands ($v_x, \omega_z$).
  * `/fusion/debug_image` & `/fusion/target_marker` $\rightarrow$ Real-time RViz HUD & 3D visualization.

> **Speaker Notes:**
> "Here is our overall system architecture. Sensor streams from the camera and LiDAR are synchronized via ROS message subscribers. Visual centroids are transformed using the ROS TF tree, matched against laser point clouds, and fed into our 10 Hz controller which commands velocity to the robot base."

---

## Slide 5: Visual Perception & Line-of-Sight Unprojection
* **Dual-Band HSV Thresholding:**
  * Red wraps around the circular hue boundary ($0^\circ$ and $180^\circ$).
  * Mask 1: $H \in [0, 10], S \in [100, 255], V \in [100, 255]$
  * Mask 2: $H \in [160, 179], S \in [100, 255], V \in [100, 255]$
  * $\text{Mask} = \text{Mask}_1 \lor \text{Mask}_2$
* **Noise Suppression & Centroid Analysis:**
  * Morphological opening and closing with $5\times 5$ structuring element.
  * External contour extraction with area thresholding ($A > 250\text{ px}^2$).
  * Centroid computation via spatial moments: $u = M_{10}/M_{00}, v = M_{01}/M_{00}$.
* **3D Ray Unprojection:**
  $$\vec{r}_{\text{cam}} = \left[\frac{u - c_x}{f_x}, \; \frac{v - c_y}{f_y}, \; 1.0\right]^T$$

> **Speaker Notes:**
> "The visual pipeline first isolates the red target using a dual-band HSV filter to accommodate red hue wraparound. After morphological noise filtering, image moments compute the centroid pixel $(u, v)$. Using the camera intrinsic matrix, we unproject this 2D pixel into a 3D unit ray in camera coordinates."

---

## Slide 6: Geometric Camera–LiDAR Sensor Fusion
* **The Parallax Problem:**
  * Camera optical origin: $X = +0.069\text{ m}, Y = -0.047\text{ m}$ (forward and right offset).
  * LiDAR scanner origin: $X = -0.064\text{ m}, Y = 0.000\text{ m}$ (center-rear offset).
  * Physical baseline offset: $\Delta X = 13.3\text{ cm}, \Delta Y = 4.7\text{ cm}$.
  * At close range ($<0.8\text{ m}$), naive angular matching fails with an angular error up to $9.5^\circ$.
* **The Solution: Metric Orthogonal Ray-to-Point Matching:**
  1. Transform camera origin $\vec{C} = (X_c, Y_c)$ and ray direction $\hat{d} = (d_x, d_y)$ to `base_footprint`.
  2. Convert each laser range $r_i$ at angle $\theta_i$ to Cartesian coordinates $\vec{p}_i = (p_{x,i}, p_{y,i})$.
  3. Calculate the perpendicular distance from point to ray:
     $$d_{\perp, i} = |(p_{x,i} - X_c)d_y - (p_{y,i} - Y_c)d_x|$$
  4. Associate points where $d_{\perp} \le 0.20\text{ m}$ and $\vec{v}\cdot\hat{d} > 0$.
  5. Select the closest return: yields true metric distance $D^*$ and true bearing $\Phi^*$.

> **Speaker Notes:**
> "A major innovation in this work is resolving sensor parallax. On the TurtleBot3 Waffle, the camera is mounted 13.3 cm in front of and 4.7 cm to the right of the LiDAR. Comparing raw angles causes mismatches at close range. We solve this by projecting both sensors into the robot base frame and calculating the orthogonal distance between laser points and the camera ray in physical meters."

---

## Slide 7: 4-Way Spatial Sectorization & Reactive Control
* **Continuous 360° Slicing:**
  * **Front ($[-30^\circ, +30^\circ]$):** Obstacle clearance $d_{\text{front}}$
  * **Left ($[+30^\circ, +120^\circ]$):** Lateral clearance $d_{\text{left}}$
  * **Right ($[-120^\circ, -30^\circ]$):** Lateral clearance $d_{\text{right}}$
  * **Back ($|\theta| \ge 120^\circ$):** Reverse safety buffer $d_{\text{back}}$
* **Multi-Directional Decision Logic:**
  * **Imminent Collision ($d_{\text{front}} < 0.25\text{ m}$):** Reverses backward ($v_x = -0.10\text{ m/s}$) if $d_{\text{back}} > 0.30\text{ m}$.
  * **Front Blocked ($0.25\text{ m} \le d_{\text{front}} < 0.55\text{ m}$):** Executes active curved evasion ($v_x = 0.08\text{ m/s}, \omega_z = \pm 0.40\text{ rad/s}$) toward the more open side ($\max(d_{\text{left}}, d_{\text{right}})$).
  * **Target Approach:** Proportional steering with smooth linear deceleration ($v_x \propto (D^* - 0.55\text{ m})$) and dynamic wall centering.
  * **Target Lost / Search:** Cruises forward along open corridors ($v_x = 0.15\text{ m/s}$) with sinusoidal scanning sweeps.

> **Speaker Notes:**
> "Instead of looking only at the front, our controller monitors all 4 directions simultaneously. If an obstacle appears ahead, it does not stop dead in its tracks; it curves smoothly into the open adjacent lane. If trapped in a cul-de-sac, it verifies rear clearance and reverses out safely."

---

## Slide 8: Simulation Setup & Experimental Test Scenarios
* **Gazebo Arena Setup:**
  * Standard hexagonal arena containing 9 cylindrical columns ($1.1\text{ m}$ spacing).
  * Multi-obstacle corridor setup: cylinder obstacle in the direct corridor path at $(-0.3, -0.5)$ and secondary box at $(0.5, 0.3)$.
  * Target red cube placed down the corridor at $(1.0, -0.5)$.
* **Visual Telemetry & Debug HUD:**
  * Top-Right 4-Way Radar Widget on `/fusion/debug_image` with color coding (Green = Clear, Yellow = Caution, Red = Blocked).
  * Real-time 3D target sphere visualization on `/fusion/target_marker` in RViz.

> **Speaker Notes:**
> "This slide shows our simulation setup in Gazebo. We benchmarked the robot in an obstacle-dense arena. On the camera stream, our custom HUD overlays real-time distance measurements for Front, Left, Right, and Back sectors, along with the estimated target location in RViz."

---

## Slide 9: Preliminary Results & Technical Deliverables
* **Validated Capabilities:**
  * Successful visual acquisition of target cube from $2.0\text{ m}$ distance.
  * Smooth range reduction from $1.11\text{ m}$ down to the $0.55\text{ m}$ stopping boundary.
  * Complete resolution of the previous failure mode where the robot collided with adjacent unmodeled pillars.
  * Active curving evasion verified around mid-corridor obstacles without stalling.
* **Code Repository & Documentation:**
  * Workspace: `~/robot_fusion_ws/`
  * Launch automation: `bringup.launch`, `simulation.launch`, `fusion_node.launch`
  * Configurable parameters: `fusion_params.yaml`
  * Full technical documentation: `README.md` and IEEE proposal report `proposal_report.tex`.

> **Speaker Notes:**
> "Our preliminary trials confirm that the robot tracks target range accurately from over 2 meters down to the exact stopping threshold. By replacing pure in-place rotation with active forward curved evasion, the robot successfully maneuvers through narrow pillar corridors without getting pinned."

---

## Slide 10: Timeline, Work Breakdown & Next Steps
* **Phase 1--4 (Completed):** Simulation configuration, vision pipeline, geometric fusion, 4-way spatial controller, launch automation.
* **Phase 5 (Weeks 9--10, In Progress):** Multi-obstacle experimental trial logging and rosbag telemetry recording.
* **Phase 6 (Weeks 11--12):** Quantitative benchmarking across 20 trials per scenario:
  * Collision Rate (\%)
  * Avoidance Success Rate (\%)
  * Minimum Obstacle Clearance (m)
  * Trajectory Path Length vs. Optimal Euclidean Distance (m)
  * Navigation Time (s)
* **Phase 7 (Weeks 13--14):** Final thesis report, presentation deck, and open-source GitHub release.

> **Speaker Notes:**
> "Looking ahead, the remaining work focuses on rigorous statistical benchmarking over multiple trial runs, logging trajectories, calculating collision and success rates, and preparing the final thesis report and code release."

---

## Slide 11: Summary & Conclusion
* **Key Achievements:**
  * Integrated Camera–LiDAR sensor fusion combining complementary visual tracking with precise metric ranging.
  * Eliminated sensor mounting parallax using 3D ray-to-point orthogonal distance matching.
  * 4-way omnidirectional hazard perception with active curved evasion and dead-end escape.
  * Complete software architecture implemented in ROS Noetic and validated in Gazebo.
* **Thank You! Questions & Discussion**

> **Speaker Notes:**
> "To conclude, this project demonstrates a reliable, multimodal sensor fusion framework that solves sensor parallax, avoids side collisions, and delivers smooth target tracking. Thank you for your time and attention. I am now open to your questions and feedback."
