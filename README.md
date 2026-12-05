# Greenswip Robotics Software & AI Intern Assignment

**ROS 2 Localization, Perception-to-Control & Nav2 Pipeline**

This repository contains the completed 3 modules, configuration fixes, and debugging documentation for the Greenswip (Revati Technologies) ROS 2 autonomy pipeline assignment.

---

## Target Environment & Prerequisites

* **OS:** Ubuntu Linux (22.04)
* **ROS 2 Distribution:** ROS 2 Humble
* **Dependencies:**
* ```bash
  sudo apt install ros-humble-robot-localization ros-humble-nav2-simple-commander ros-humble-rviz2
  pip install opencv-python numpy pyyaml
  ```

---

## Repository Structure

| File                         | Description                                                                                                                 |
| :--------------------------- | :-------------------------------------------------------------------------------------------------------------------------- |
| `mock_sensors.py`          | Publishes simulated `/wheel/odom` (20 Hz), `/imu/data` (20 Hz), and `base_footprint → base_link` static TF.          |
| `ekf_buggy.yaml`           | Original buggy `robot_localization` config (kept for baseline comparison).                                                |
| `ekf_fixed.yaml`           | Fixed EKF config (resolved timeout, frequency alignment, and conflicting yaw/acceleration fusion).                          |
| `Vision_control_node.py`   | Completed Module B perception-to-control node with deadband, turn slowdown, `/manual_override`, and 0.5s safety watchdog. |
| `sample_path.mp4`          | 15-second test video feed for Module B.                                                                                     |
| `nav2_params_snippet.yaml` | Configured for 0.8m × 0.6m Ackermann vehicle with 1.2m min turning radius (RPP + Smac Hybrid-A* + rectangular footprint).  |
| `nav2_commander_task.py`   | Completed Module C `BasicNavigator` 3-waypoint mission with `/pause_nav` immediate abort.                               |
| `mock_nav2_server.py`      | Lightweight mock Nav2 action server (updated with `MultiThreadedExecutor` for live goal cancellation).                    |
| `module_a.rviz`            | Saved RViz2 config for Module A (`odom` fixed frame, TF tree, and `/odometry/filtered` display).                        |
| `module_c.rviz`            | Saved RViz2 config for Module C (`map` fixed frame, rectangular footprint polygon, waypoint markers, and simulated pose). |
| `DEBUG_LOG.md`             | Detailed AI-assisted debugging log, before/after measurements, and root-cause analysis.                                     |

---

## How to Run

Make sure ROS 2 is sourced in every terminal (`source /opt/ros/humble/setup.bash`) and run commands from the repository root directory.

### Module A: Localization, TF Tree & Sensor Fusion

Open **4 terminals**:

1. **Terminal 1 — Mock Sensors:**

   ```bash
   python3 mock_sensors.py
   ```
2. **Terminal 2 — Missing Static TF (`base_link → imu_link`):**

   ```bash
   ros2 run tf2_ros static_transform_publisher \
     --x 0 --y 0 --z 0.1 \
     --roll 0 --pitch 0 --yaw 0 \
     --frame-id base_link --child-frame-id imu_link
   ```
3. **Terminal 3 — Fixed EKF Node:**

   ```bash
   ros2 run robot_localization ekf_node --ros-args --params-file ekf_fixed.yaml
   ```
4. **Terminal 4 — Verify & Visualize:**

   ```bash
   ros2 run tf2_ros tf2_echo base_footprint imu_link
   ```

   ```bash
   ros2 topic hz /odometry/filtered
   ```

   ```bash
   ros2 run rviz2 rviz2 -d module_a.rviz
   ```

![Alt text](images/module_a.png)

---

### Module B: Perception-to-Control with Damping & Hardware Safety

Open **3 terminals**:

1. **Terminal 1 — Run Vision Control Node:**

   ```bash
   python3 Vision_control_node.py --ros-args -p video_path:=sample_path.mp4
   ```
2. **Terminal 2 — Monitor `/cmd_vel` (start this to check):**

   ```bash
   ros2 topic echo /cmd_vel
   ```
3. **Terminal 3 — Test Manual Override (during the 15-second video):**

   ```bash
   # Halt immediately (0.0 linear, 0.0 angular)
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
   ```

   ```bash
   # Release override to resume tracking
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
   ```

   *(Let the 15-second video finish to observe the 0.5-second safety watchdog automatically halt the vehicle.)*

![Alt text](images/module_b.png)

---

### Module C: Nav2 Configuration & Simple Commander Interrupt

Open **4 terminals**:

1. **Terminal 1 — Mock Nav2 Action Server:**
   ```bash
   python3 mock_nav2_server.py
   ```
2. **Terminal 2 — RViz2 Visualization:**
   ```bash
   ros2 run rviz2 rviz2 -d module_c.rviz
   ```
3. **Terminal 3 — Launch 3-Waypoint Mission:**
   ```bash
   python3 nav2_commander_task.py
   ```
4. **Terminal 4 — Trigger Mid-Run Abort:**
   ```bash
   ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
   ```

![Alt text](images/module_c.jpeg)

---



## Demo Video

Watch the unedited demonstration covering Modules A, B, and C here:

- [Greenswip ROS 2 Assignment — Demo Video (Google Drive)](https://drive.google.com/drive/folders/1jhKrjf4O9h8yYbEVa9QAHjyCbPRPZogp?usp=sharing)

## Assumptions

1. **IMU Mounting Offset (Module A):** Because no URDF or physical IMU offset was specified, `imu_link` is mounted `0.1m` directly above `base_link` with zero rotation (`base_footprint → imu_link` total `z = 0.25m`).
2. **EKF Update Frequency (Module A):** Aligned `ekf_fixed.yaml` `frequency` to `20.0 Hz` to match the `20 Hz` (`0.05s`) mock sensor publishing rate, eliminating beat-frequency jitter.
3. **Mock Action Server Concurrency (Module C):** Updated `mock_nav2_server.py` from `rclpy.spin()` to `MultiThreadedExecutor` with a `ReentrantCallbackGroup` so `cancel_callback` can preempt the blocking `execute_callback` loop live in RViz2.
