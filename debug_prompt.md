# Debug & Prompt Log

## 1. AI Tool & How I Used It

* **AI Tool:** Google Gemini
* **Approach:** Instead of copy-pasting everything at once, I debugged one module at a time, ran every command live on Ubuntu + ROS 2 Humble, and fixed issues whenever the terminal or RViz2 showed unexpected behavior.
* **Key Prompts I Used:**

  * *"Explain what they are asking in this assignment and what I should do."*
  * *"Let's solve Module A step by step — teach me how to debug and verify each issue."*
  * *"Should I change `imu.child_frame_id = 'base_link'` in `mock_sensors.py`?"*
  * *"Why did `static_transform_publisher` show a deprecated warning? What is the new style?"*
  * *"Explain Module B in a simpler way (deadband, turn slowdown, override, watchdog)."*

  ## ROS 2 Debugging Commands I Used


  * **`ros2 node list`** — Lists all currently active ROS 2 nodes  .
  * **`ros2 topic list`** — Lists all active topics .
  * **`ros2 topic echo /topic`** — Prints live messages from a topic (e.g., `/cmd_vel`, `/odometry/filtered`) to verify output values.
  * **`ros2 topic hz /topic`** — Measures the live publishing rate (Hz) and timing jitter of a topic .
  * **`ros2 topic pub --once /topic <type> "{data: true}"`** — Publishes a single test message to specfic topic like /cmd vel .
  * **`ros2 run rqt_graph rqt_graph`** — Opens a visual graph of all active nodes and topic connections to inspect data flow.

---

## 2. AI Mistakes & Runtime Bugs I Caught and Fixed

1. **Old CLI Command Warning (Module A)**

   * **What happened:** The AI first gave the old positional command (`static_transform_publisher 0 0 0.1 0 0 0 base_link imu_link`), which printed a warning in ROS 2 Humble:
     ```text
     [WARN] [1796344913.412969004] []: Old-style arguments are deprecated; see --help for new-style arguments
     ```
   * **Fix:** Switched to the new flag-based command (`--x 0 --y 0 --z 0.1 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id imu_link`) so it runs with zero warnings.
2. **Watchdog Overshoot & False Trigger (Module B)**

   * **What happened:** The first version of `Vision_control_node.py` checked the watchdog every `0.1s` (10 Hz). When the video ended, it triggered late at `0.60s` instead of `0.50s`:

     ```text
     [INFO] [1796384495.835102502] [vision_control_node]: VisionControlNode started. Listening on /manual_override.
     [WARN] [1796384511.427316115] [vision_control_node]: WATCHDOG TRIGGERED: No camera frames for 0.60s. Stopping vehicle.
     ```

     Also, during `/manual_override`, the watchdog falsely triggered because `last_frame_time` was not being refreshed.
   * **Fix:** Changed the watchdog timer to `0.02s` (50 Hz) and skipped/refreshed the watchdog while manual override is active. After fixing, it triggered cleanly at `~0.52s` when the video ended.
3. **Crash on Ctrl+C (Module B)**

   * **What happened:** Pressing `Ctrl+C` threw `RCLError: rcl_shutdown already called` because `rclpy.shutdown()` was called unconditionally in `finally:`.
   * **Fix:** Added `if rclpy.ok(): rclpy.shutdown()` for a clean exit.
4. **Robot Kept Moving After `/pause_nav` (Module C)**

   * **What happened:** When I published `/pause_nav` (`True`), `nav2_commander_task.py` sent the cancel request, but the robot kept moving in RViz2. This happened because `mock_nav2_server.py` used single-threaded `rclpy.spin()`, which got blocked by `time.sleep(0.1)` inside `execute_callback` and could not process `cancel_callback`.
   * **Fix:** Updated `mock_nav2_server.py` to use `MultiThreadedExecutor` with `ReentrantCallbackGroup`. After fixing, the robot froze immediately in RViz2 and logged `GOAL CANCELED — RECOVERY TRIGGERED!`.

---

## 3. Step-by-Step Verification & Logs

### Module A: Localization & TF Tree Fix

**What was broken:**

1. `imu_link` was not connected to `base_link` in the TF tree.
2. `sensor_timeout: 0.01` was shorter than the `0.05s` (20 Hz) sensor rate, causing constant timeouts.
3. `odom0_config` fused yaw (`true`) even though `mock_sensors.py` leaves wheel yaw at `0.0`, fighting the `0.2 rad/s` turn rate. `imu0_config` also fused constant `linear_acceleration.x`.

**Before Fix (Logs):**

* `tf2_echo base_footprint imu_link`:
  ```text
  [INFO] [1796342799.248213393] [tf2_echo]: Waiting for transform base_footprint ->  imu_link: Invalid frame ID "imu_link" passed to canTransform argument source_frame - frame does not exist
  ```
* `ros2 topic hz /odometry/filtered` (blind 30 Hz predictions due to `0.01s` timeout):
  ```text
  average rate: 29.998
      min: 0.032s max: 0.035s std dev: 0.00031s window: 338
  ```
* `ekf_node` terminal warning: `[PASTE YOUR EXACT TERMINAL 2 WARNING HERE]`

**After Fix (Logs):**

* `tf2_echo base_footprint imu_link`:
  ```text
  At time 0.0
  - Translation: [0.000, 0.000, 0.250]
  - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
  ```
* `ros2 topic hz /odometry/filtered` (after fixing timeout to `0.1s` and matching EKF frequency to `20.0 Hz`):
  ```text
  average rate: 19.997
      min: 0.049s max: 0.051s std dev: 0.00028s window: 83
  ```
* `ekf_node` terminal: **Zero warnings**, smooth circular motion in RViz2.

**Mandatory Before vs. After Measurements:**

| Metric                                         | Before (`ekf_buggy.yaml`)                                        | After (`ekf_fixed.yaml` + Static TF)                                  |
| ---------------------------------------------- | ------------------------------------------------------------------ | ----------------------------------------------------------------------- |
| **Terminal Warnings (`ekf_node`)**     | `[PASTE YOUR EXACT TERMINAL 2 WARNING FROM ekf_buggy.yaml HERE]` | **Zero warnings**                                                 |
| **`tf2_echo base_footprint imu_link`** | `Invalid frame ID "imu_link" ... frame does not exist`           | `Translation: [0.000, 0.000, 0.250]` (clean)                          |
| **`ros2 topic hz /odometry/filtered`** | `~29.998 Hz` (blind prediction due to `0.01s` timeout)         | `19.997 Hz` (`min: 0.049s`, `max: 0.051s`, `std dev: 0.00028s`) |

---

### Module B: Vision Control & Safety Verification

* **Straight path (5% deadband):** `linear.x = 0.5`, `angular.z = 0.0` (no jitter).
* **Sharp turn:** `angular.z` clamped to `±0.8`, `linear.x` automatically slowed down to `0.15`.
* **`/manual_override` (`True`):** Immediately dropped to `0.0, 0.0` with no false watchdog trigger.
* **Video end:** Watchdog triggered at `~0.52s` and locked `/cmd_vel` to `0.0, 0.0`.

---

### Module C: Nav2 & Interrupt Verification

* `mock_nav2_server.py` loaded `SmacPlannerHybrid`, `RegulatedPurePursuitController`, and the `0.8m × 0.6m` rectangular footprint (`[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]`).
* In RViz2 (`Fixed Frame: map`), the rectangular footprint moved toward the 3 green waypoint spheres and stopped immediately mid-path when `/pause_nav` (`True`) was published.
* Kill All Duplicate `mock_nav2_server.py` Processes

  * pkill -f mock_nav2_server.py 	# killing any process
  * ps aux | grep mock_nav2_server.py  		# to check this process is running or not



  bug:-

  Encounter this error failed with `TaskResult.UNKNOWN` because **two instances of `mock_nav2_server.py` are running at the same time** (that's what triggered `There may be more than one action server for the action 'follow_waypoints'`), and calling `navigator.cancelTask()` inside `pause_callback` caused a recursive spin hang.

  $ python3 nav2_commander_task.py
  [INFO] [1796510626.186254146] [basic_navigator]: Sending 3-waypoint mission to follow_waypoints...
  [INFO] [1796510626.187080608] [basic_navigator]: Following 3 goals....
  [ERROR] [1796510626.198212369] [basic_navigator]: Navigation mission ended with result: TaskResult.UNKNOWN

fixed : -

Moving `navigator.cancelTask()` into the `while` loop takes 30 seconds and ensures:

* **Clean exit:** The script stops and exits on its own the moment `/pause_nav` (`True`) arrives—no `Ctrl+C` needed.
