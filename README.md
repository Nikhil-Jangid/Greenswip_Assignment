# Greenswip Robotics Software & AI Assignment

ROS 2 localization, perception-to-control and Nav2 pipeline for an Ackermann-steered
vehicle (0.8 m × 0.6 m, 1.2 m minimum turning radius).

| Module | What it does | Code |
|---|---|---|
| **A** Localization | Fixed EKF (robot_localization) fusing mock wheel odometry + IMU, with a complete TF tree | [`module_a_localization/`](module_a_localization/) |
| **B** Vision control | Tracks the green target in a video and publishes `/cmd_vel` with deadband, turn slowdown, manual override and a 0.5 s watchdog | [`module_b_vision/`](module_b_vision/) |
| **C** Nav2 | Regulated Pure Pursuit + Smac Hybrid-A* config for the rectangular vehicle; 3-waypoint mission with a `/pause_nav` abort | [`module_c_nav2/`](module_c_nav2/) |

Every fix was measured before and after. The full record, including the mistakes the AI
made and how they were caught, is in **[DEBUG_LOG.md](DEBUG_LOG.md)**.

## Environment

Tested on **Ubuntu 24.04 + ROS 2 Jazzy** (robot_localization 3.8.4, Nav2 1.3.14,
OpenCV 4.6). Humble and Iron were not tested.

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-robot-localization ros-jazzy-navigation2 \
                 ros-jazzy-nav2-simple-commander python3-opencv python3-yaml
```

No build step is needed: every node is a plain Python script, and the launch files are
run directly by path. Run all commands below **from the repository root**, in terminals
where ROS 2 is sourced:

```bash
source /opt/ros/jazzy/setup.bash
```

## Repository layout

```
Resources/Greenswip_autonomy_sprint/   provided files, kept unmodified for reference
module_a_localization/
  config/ekf.yaml                      fixed EKF config (each change commented)
  launch/module_a.launch.py            mock sensors + imu_link TF + EKF + RViz2
  rviz/module_a.rviz
module_b_vision/
  vision_control_starter.py            completed vision controller
module_c_nav2/
  config/nav2_params.yaml              RPP + Smac Hybrid-A* + rectangular footprint
  nav2_commander_task.py               3-waypoint mission with /pause_nav abort
  mock_nav2_server.py                  fixed copy of the provided mock (changes marked # FIX)
  launch/module_c.launch.py            mock server + RViz2
  rviz/module_c.rviz
docs/module_a/                         TF tree before / after
DEBUG_LOG.md                           AI usage, mistakes caught, measurements
```

---

## Module A: Localization, TF tree and sensor fusion

```bash
# Terminal 1: mock sensors, IMU mounting transform, EKF and RViz2
ros2 launch module_a_localization/launch/module_a.launch.py

# Terminal 2: checks
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo base_footprint imu_link
ros2 topic echo /diagnostics
ros2 run tf2_tools view_frames
```

Add `rviz:=false` to the launch command to run without RViz2. In RViz2 (fixed frame
`odom`), the green arrows of `/odometry/filtered` and the TF axes move smoothly around
the mock robot's 2 m circle.

| | Before (`ekf_buggy.yaml`) | After |
|---|---|---|
| Terminal warning | EKF silent; TF: `Invalid frame ID "imu_link" passed to canTransform argument source_frame - frame does not exist` | none |
| `ros2 topic hz /odometry/filtered` | `average rate: 30.000` | `average rate: 29.999` |
| TF tree | `odom → base_footprint → base_link` | `odom → base_footprint → base_link → imu_link` |
| Yaw | frozen near 0° | tracks the 0.2 rad/s turn |
| `/diagnostics` | ERROR `No events recorded.` | OK |

The five fixes (DEBUG_LOG.md A.4–A.8):
1. Added the missing `base_link → imu_link` transform.
2. Set `sensor_timeout` to 0.0333 (1/frequency).
3. Stopped fusing odometry yaw, which is a constant 0°.
4. Enabled `print_diagnostics`.
5. Stopped fusing the IMU's bogus forward acceleration.

## Module B: Perception-to-control with damping and hardware safety

```bash
# Terminal 1: the controller (plays Resources/.../sample_path.mp4 by default)
python3 module_b_vision/vision_control_starter.py

# Terminal 2: watch the commands
ros2 topic echo /cmd_vel

# Terminal 3: manual override
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"    # halt
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"   # resume
```

| Requirement | Implementation | Measured |
|---|---|---|
| Velocity limits | clamped to `max_linear_vel` 0.5 m/s, `max_angular_vel` 0.8 rad/s | never exceeded |
| No jitter near centre | ±5 % deadband, continuous at its edge | 0 non-zero steering commands while the target is centred (4–7.5 s) |
| Slow down in sharp turns | `v = 0.5 × max(0.3, 1 − 0.7·\|ω\|/0.8)` | 0.193 m/s in the hard turn (8.5–10.5 s), against 0.5 without |
| `/manual_override` True | zero Twist published from the callback, held until False | zero command 1.2 ms after the override |
| 0.5 s watchdog | stop if no frame for 0.4 s, checked at 20 Hz (worst case 0.45 s) | stop 447–448 ms after the last frame |

Tunable parameters, e.g. `--ros-args -p deadband:=0.08`: `video_path`,
`max_linear_vel`, `max_angular_vel`, `deadband`, `turn_slowdown`, `min_speed_scale`,
`frame_timeout`, `watchdog_rate_hz`.

When the video ends the node logs `Video stream ended`, then
`Watchdog: no camera frame for 0.45 s, stopping vehicle`, and keeps publishing a zero
Twist.

## Module C: Nav2 configuration and Simple Commander interrupt

```bash
# Terminal 1: mock Nav2 server (fixed copy, loading our params) + RViz2
ros2 launch module_c_nav2/launch/module_c.launch.py

# Terminal 2: the 3-waypoint mission
python3 module_c_nav2/nav2_commander_task.py

# Terminal 3: abort mid-run (prepare it before starting the mission)
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```

The mission lasts about 7.5 s (waypoints at ~2.5, 5.0 and 7.5 s), so have the
`/pause_nav` command typed in advance. The `ros2` CLI takes about 1 s to start before it
publishes. Once the message is out, the commander logs its warning within about 1 ms and
the task is canceled within about 75 ms.

Expected output:
- **Server startup** reports the config in use:
  `Active Planner: nav2_smac_planner::SmacPlannerHybrid`,
  `Active Controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`,
  and the rectangular footprint.
- **Without a pause:** `Reached waypoint 1/2/3`, then `Mission complete: all 3 waypoints reached`.
- **With a pause:** `/pause_nav received True: aborting the active navigation task`,
  then `GOAL CANCELED — RECOVERY TRIGGERED!` from the server, then
  `Mission aborted: navigation task canceled via /pause_nav`.

RViz2 (fixed frame `map`) shows the orange 0.8 × 0.6 m footprint moving toward the green
waypoint spheres.

The config was also validated against the **real** `controller_server` and
`planner_server`. Both configure cleanly, and the planner reports
`not allowing unknown traversal … Using motion model: Dubin`.

**Why the mock server is a fixed copy:** the provided `mock_nav2_server.py` runs its
action server on a single-threaded executor and blocks in `time.sleep()` during a goal,
so it cannot process a cancel until the goal has finished. With the original, a
`/pause_nav` abort is never honoured and the mission completes. The copy adds a
`ReentrantCallbackGroup` and a `MultiThreadedExecutor`, marked `# FIX`. See DEBUG_LOG.md
2.1 and C.3.

---

## Assumptions

Where the brief left details open, these choices were made (DEBUG_LOG.md, *Decisions and
assumptions*):

- **IMU mounting:** at the `base_link` origin, axes aligned. No offset is given; the mock
  IMU data is consistent with this.
- **Module A fixed frame:** `odom`. The EKF runs with `world_frame: odom`, and nothing in
  Module A provides a map.
- **Target lost (Module B):** if the green target is not detected, the vehicle stops
  rather than driving blind.
- **End of video (Module B):** treated like a failed camera. Frames simply stop, and the
  watchdog brings the vehicle to rest.
- **Forward-only driving (Module C):** `DUBIN` motion model and `allow_reversing: false`.
  The brief does not mention reversing.
- **Footprint origin:** `base_link` at the geometric centre of the 0.8 × 0.6 m rectangle.
- **Footprint on the global costmap too:** Smac Hybrid-A* collision-checks against the
  global costmap, and `track_unknown_space: true` is required for `allow_unknown: false`
  to have any effect.
- **`waitUntilNav2Active()` is not called:** it waits for the lifecycle-managed `amcl` and
  `bt_navigator` nodes, which the mock does not provide.

## Known shutdown messages

These appear only when you press **Ctrl+C**, never while running:
- **Module A:** the provided `mock_sensors.py` (used unmodified) prints a traceback and
  `process has died … exit code 1`, because it does not handle shutdown.
- **Module C:** `ros2 launch` may report `process has died … exit code -2` for its
  nodes, when the terminal and the launch system both deliver Ctrl+C.

---

## About this documentation

This README was written with AI assistance (Claude Code) and kept in line with the
project files as they changed. Every command and result in it was checked by running it
on the environment listed above. How AI was used across the whole assignment, including
the mistakes it made and how they were caught, is recorded in [DEBUG_LOG.md](DEBUG_LOG.md).
