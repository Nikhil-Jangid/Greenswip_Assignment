# Debug & Prompt Log

Log of how I used AI on the Greenswip ROS 2 autonomy assignment: what I asked, where the AI was wrong, and how each fix was checked with a real runtime measurement.

**Environment:** Ubuntu Linux, ROS 2 Jazzy, RViz2, OpenCV 4.6.0

---

## 1. AI tools used and initial prompts

| Tool | Model | Used for |
|---|---|---|
| Claude Code (CLI agent) | Claude Opus 5.5 | Reading the brief and starter files, running ROS 2 nodes, measuring behaviour, drafting code and config |

### Initial prompts

_Lightly edited for spelling and clarity; intent and order unchanged._

1. **Scoping:** "Read the assignment brief (PDF) and every file in the
   company-provided `Resources/` folder. Summarise the requirements for
   Modules A–C and flag any bugs or inconsistencies in the starter files.
   This repo will be submitted publicly, so keep it clean: no temporary or
   tooling files."
2. **Change check:** "The company has updated the resources. Re-scan
   `Resources/`, tell me exactly what changed, and check whether the new
   files behave correctly."
3. **Process setup:** "Create `DEBUG_LOG.md` and keep it updated with the
   entries I approve from my work. Your role is to refine the wording,
   tone and sentence structure; show me each draft and apply it only after
   I approve."

### How I worked with the AI

- I treated AI output as a **hypothesis** until a runtime measurement confirmed it.
- Each fix is checked against a number taken before and after it (`ros2 topic hz`, message counts, cancel timing), not against "it looks right".
- I did throwaway tests outside the repo so the repo only holds deliverables.

---

## 2. AI mistakes, hallucinations and traps caught

Each entry: **what the AI did or would have done** → **why it is wrong** → **how it was caught**.

### 2.1 `mock_nav2_server.py` blocks its own executor, so cancelling cannot work (provided-code trap)

- **Risk:** The usual AI-written Simple Commander abort, `navigator.cancelTask()` called when `/pause_nav` is `True`, looks correct when you read it. Against this server it does nothing useful, and an AI would keep "fixing" the commander side.
- **Root cause:** `execute_callback` calls `time.sleep(0.1)` in a loop and is served by the default single-threaded `rclpy.spin()`. Nothing else in the node runs while a goal executes: not the cancel service, not the footprint timer.
- **How it was isolated** (throwaway params file, private `ROS_DOMAIN_ID`):

  | Test | Result |
  |---|---|
  | `/local_costmap/published_footprint` messages in 4 s, idle | 14 |
  | Same, during an active goal | **0** |
  | Cancel sent 1.0 s into a 3-waypoint goal | Cancel answered **6.55 s** later (`return_code=3`); server logged waypoints 1, 2 and 3 as reached; final status **SUCCEEDED** (4), not CANCELED (5) |

- **Fix:** a fixed copy (`module_c_nav2/mock_nav2_server.py`, changes
  marked `# FIX`, original kept) uses a `ReentrantCallbackGroup` and a
  `MultiThreadedExecutor`. Measured with the real commander: cancel
  processed **+3 ms** after `/pause_nav`, against **never** with the
  original (C.3).

### 2.2 Wrong root cause: "all-zero quaternion" in wheel odometry (refuted at runtime)

- **What the AI claimed:** from reading `mock_sensors.py`, which never
  sets `odom.pose.pose.orientation`, the AI concluded the odometry
  publishes an invalid `(0, 0, 0, 0)` quaternion.
- **Why it was wrong:** in ROS 2, `geometry_msgs/Quaternion` defaults to
  `w = 1.0`. Echoing `/wheel/odom` showed `x 0, y 0, z 0, w 1`: a valid
  identity rotation. The AI applied a ROS 1 / all-zeros assumption
  without checking.
- **The real fault:** the orientation is valid but **constant at 0°**
  while the robot turns. Fusing it with confident variance (0.02) pinned
  the EKF's yaw at 0°.
- **How it was caught:** the hypothesis was kept marked "suspected"
  until a runtime check; a single `ros2 topic echo /wheel/odom` refuted
  it.
- **Lesson:** the fix suggested (stop fusing odom yaw) happened to be
  right, but for the wrong reason. Verify the data, not just the code.

### 2.3 Tooling slip: Python's `-I` flag hid `rclpy` (my AI agent's mistake, not a hallucination)

- **What happened:** The agent first ran its cancel test script with `python3 -I`, which ignores `PYTHONPATH`. The ROS Python packages were not found, giving `ModuleNotFoundError: No module named 'rclpy'`.
- **Fix:** Re-ran without `-I`, after sourcing `/opt/ros/jazzy/setup.bash`.
- **Lesson:** ROS 2 Python depends on the sourced environment; anything that isolates Python from it breaks imports.

### 2.4 Unreliable measurement: `ros2 topic hz` under `timeout` printed nothing

- **What happened:** Wrapping `ros2 topic hz` in `timeout 4` printed no average, even for a topic that was publishing. That nearly led to the wrong conclusion that the topic was dead.
- **Fix:** Counted the messages that actually arrived (`ros2 topic echo --field header.stamp.sec | grep -c`) over a fixed window.
- **Lesson:** Check the measuring tool before trusting a "no data" result.

### 2.5 Test artefact: orphaned nodes produced a false "60 Hz duplicate" fault

- **What happened:** The AI agent's measurement script stopped each run
  with `kill -9` on the `ros2 run` wrapper. That kills the wrapper but
  leaves the real `ekf_node` process running as an orphan. Later runs on
  the same `ROS_DOMAIN_ID` therefore had two or more EKFs publishing to
  `/odometry/filtered` at once.
- **The false result:** this produced a reported "60 Hz rate with
  duplicate timestamps", which was briefly logged as a real fault exposed
  by fix 1.
- **How it was caught:** later runs made no physical sense: the rate kept
  climbing (60 → 118 → 123 Hz), timestamps went *backwards*, and a new
  `Failed to meet update rate` error appeared. `ps` then showed six
  orphaned `ekf_node` processes and four static transform publishers.
- **Fix:** every node is now started in its own process group and stopped
  as a group. Each run first refuses to start if any stray node exists,
  confirms `Publisher count: 1` on `/odometry/filtered`, and checks that
  nothing survives shutdown. All Module A measurements were then
  re-taken.
- **Lesson:** check that the test setup is clean before trusting a
  surprising result. A single `ros2 topic info` publisher count would
  have caught this immediately.

### 2.6 Wrong tuning intuition: "make `sensor_timeout` longer than the sensor period"

- **What the AI suggested:** raise `sensor_timeout` from 0.01 to 0.1 s,
  reasoning that a timeout shorter than the 50 ms sensor period must be
  causing timeouts and duplicate output.
- **Why it was wrong:** in robot_localization, `sensor_timeout` decides
  when the filter predicts forward without new data. A longer value makes
  the filter wait instead of publishing, which is the opposite of the
  intended effect. The "duplicate output" it aimed to fix was itself a
  test artefact (2.5).
- **How it was caught:** measured, not assumed: 0.1 cut the output from
  30 Hz to 19.999 Hz and raised jitter from 2.16 ms to 16.70 ms.
- **Resolution:** tested `1/frequency` = 0.0333 instead: 29.999 Hz,
  std dev 0.21 ms (see A.5).

### 2.7 Wrong prediction: "removing the IMU acceleration will make no measurable difference"

- **What the AI predicted:** because the odometry's zero twist
  covariance makes the filter trust it almost completely, the AI
  expected that removing the IMU's bogus +0.02 m/s² forward acceleration
  (fix 5) would change nothing measurable.
- **Why it was wrong:** the measurement showed the IMU term *was* biasing
  the estimate: forward speed read 0.4003 m/s (max 0.4009) before the
  fix, and exactly 0.4000 m/s after.
- **How it was caught:** the change was measured instead of skipped on
  the strength of the prediction (see A.8).
- **Lesson:** "it probably doesn't matter" is a hypothesis too. A
  30-second measurement settled it.

### 2.8 Repeat of the orphan problem: `setsid` forked, so the stop signal missed

- **What happened:** for the Module B baseline, the AI started the nodes
  with `setsid … &` and stopped them with a process-group kill on `$!`.
  `setsid` forked a new process, so `$!` held the wrong PID; the node and
  the `/cmd_vel` recorder kept running after the test.
- **How it was caught:** the post-run process check (added after 2.5)
  listed both processes. They were stopped by PID.
- **Impact:** none on the data. The node published exactly 450 messages
  (15 s × 30 fps) and then stopped, as the video ended.
- **Lesson:** the safeguard from 2.5 worked: checking for leftovers after
  every run caught a repeat of the same class of bug.

### 2.9 Analysis bug: a false "override failed" result

- **What happened:** the AI's analysis script reported that a moving
  command was published during the override (`all zero: False`).
- **Why it was wrong:** the recorder sends the override immediately after
  receiving a frame's command, so that command and the override share a
  timestamp. The window used `≥` and counted a command that arrived
  *before* the override was sent.
- **How it was caught:** instead of "fixing" the controller, the raw
  message sequence was inspected: the moving command at 2.0002 s was
  followed by a zero command at 2.0011 s.
- **Lesson:** when a test fails, check the test before changing the code.

### 2.10 Code slip: steering published as `-0.0` inside the deadband

- **What happened:** the AI-written control law computed
  `-steer × max_ang` with `steer = 0.0`, producing IEEE negative zero.
- **Why it matters:** functionally harmless, but `ros2 topic echo
  /cmd_vel` would show `z: -0.0` exactly when the demo is meant to prove
  "zero steering".
- **How it was caught:** an edge-case test printed `-0.000` for errors
  inside the deadband.
- **Fix:** `+ 0.0` normalises it; verified that no zero output has its
  sign bit set.

### 2.11 Measurement artefact: time windows aligned on the first message received

- **What happened:** the AI's analysis treated the first `/cmd_vel`
  message received as video t = 0. The recorder missed the first 11–21
  frames on different runs (publisher discovery delay), so the fixed
  time windows slid by up to 0.7 s.
- **The false result:** the final run appeared to show 11 non-zero
  steering commands in the centred segment, down to −0.199 rad/s, and
  S3 showed "2 edge samples".
- **How it was caught:** the only code change between runs was the
  negative-zero fix, which cannot change steering magnitude. The 11
  values sat at the *end* of the window as a smooth ramp: the cube
  leaving centre, not jitter.
- **Fix:** align every run on the last frame (frame 450 at 14.967 s,
  always received). All runs then agree: 0 non-zero commands, 0 flips.
- **Lesson:** a result that changes when the code didn't should be
  treated as a measurement problem first.

### 2.12 Measurement artefact: CLI start-up time reported as abort latency

- **What happened:** the AI's first abort test recorded the time *before*
  launching `ros2 topic pub --once`, then measured the commander's
  reaction from that point: ~900 ms, far from "immediate".
- **How it was caught:** the timeline didn't fit: the commander's warning
  was followed by the server's cancel only 3 ms later. A slow commander
  would not hand off that fast; the delay had to come before it.
- **Fix:** a pre-started publisher that records the time at the moment
  of publishing. True latency: **1 ms** to the warning, 3 ms to the
  server cancel.
- **Lesson:** the ~1 s is the `ros2` CLI starting up and connecting.
  Worth knowing for the live demo too.

### 2.13 Tooling slip: wrong library inspected for Smac parameters

- **What happened:** to confirm parameter names, the AI's shell glob
  `libnav2_smac_planner*.so` picked `libnav2_smac_planner_2d.so` (the 2D
  planner), which has no `minimum_turning_radius`. It could have led to
  the wrong conclusion that the parameter doesn't exist in Jazzy.
- **How it was caught:** the 2D library's own error message pointed to
  Hybrid A*, which lives in `libnav2_smac_planner.so`. Re-checked there:
  all 27 Hybrid parameters present.

<!-- Further entries are added as Modules A–C are worked through. -->

---

## 3. How runtime errors were isolated and fixes verified

### Method

1. **Baseline first.** Run the provided files unmodified and record every warning and fault before changing anything.
2. **One fix at a time.** Change a single thing, re-run the *same* commands, and record the result, so each fix is shown to work on its own.
3. **Same measurements before and after.** Every "after" number comes from the exact commands used for the baseline.
4. **AI mistakes are logged as they happen.** Any AI suggestion that turns out wrong at runtime gets an entry in section 2.
5. **Evidence is kept in `docs/`.** TF tree snapshots (`view_frames`, rendered to PNG) are stored per module.

### Decisions and assumptions

| # | Decision | Reason |
|---|---|---|
| D1 | For the submission form's "exact terminal warning", report the TF error `Invalid frame ID "imu_link" … frame does not exist`, and state that `ekf_node` itself printed no warnings | The EKF failed silently (see A.1); the TF error is the first concrete error message the fault produces |
| D2 | IMU mounted at the `base_link` origin, axes aligned (identity transform) | No mounting offset is given in the brief; the mock IMU data (`orientation.w = 1`, yaw rate about z) is consistent with an aligned mount |
| D3 | RViz fixed frame is `odom`; no `map → odom` transform is published | The EKF runs with `world_frame: odom`, and nothing in Module A provides a map. The `map` frame error in A.1 only matters if a tool asks for `map` |
| D4 | Forward-only driving (`DUBIN`, `allow_reversing: false`) | Brief specifies turning radius but not reversing; forward-only is the conservative choice and keeps planner and controller consistent |
| D5 | `base_link` at the geometric centre of the 0.8 × 0.6 m footprint | Brief gives dimensions only |
| D6 | The provided mock server is fixed in a copy; the original is kept | The `/pause_nav` abort cannot work against the original (C.3) |

### Module A: Localization / EKF

#### A.1 Baseline: running the provided `ekf_buggy.yaml` unmodified

I first ran `mock_sensors.py` and `ekf_node` with the provided config,
unchanged, to record every warning and fault before fixing anything.

```bash
python3 mock_sensors.py
ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node \
  --params-file ekf_buggy.yaml
```

**Finding: the EKF fails silently.** `ekf_node` printed no warnings, even
at `--log-level debug`. Every fault below only showed up by querying TF,
the topic contents and `/diagnostics` directly.

| # | Symptom | Evidence (exact output) |
|---|---|---|
| 1 | IMU frame missing from TF | `Invalid frame ID "imu_link" passed to canTransform argument source_frame - frame does not exist` |
| 2 | `map` frame missing | `Invalid frame ID "map" passed to canTransform argument target_frame - frame does not exist` |
| 3 | Incomplete TF tree | `view_frames`: only `odom → base_footprint → base_link` ([docs/module_a/tf_tree_before.png](docs/module_a/tf_tree_before.png)) |
| 4 | Yaw frozen | Estimated yaw stayed within 1.22°–1.77° over ~13.5 s, while the mock robot turns at 0.2 rad/s (~155° expected) |
| 5 | Diagnostics report ERROR | `odometry/filtered topic status: No events recorded.` (0.0 Hz vs. expected 25.2–35.2 Hz) |
| 6 | Rate looks healthy | `ros2 topic hz`: `average rate: 30.000`, std dev 0.28 ms |

**Lesson:** a steady 30 Hz does not mean a healthy filter. The EKF
publishes on its own timer whether or not its inputs are valid.

#### A.2 Suspected causes (to fix and verify one at a time)

| Symptom | Suspected cause in config / data |
|---|---|
| 1 | IMU messages are stamped `imu_link`, but nothing publishes `base_link → imu_link` |
| 4 | `mock_sensors.py` sends a constant identity orientation (yaw = 0°) while the robot turns, yet `odom0_config` fuses yaw from it |
| — | `sensor_timeout: 0.01` s is shorter than the 0.05 s (20 Hz) sensor period |
| 5 | Unexplained; to investigate |
| 2 | Depends on whether RViz uses `map` or `odom` as the fixed frame (decision pending) |

#### A.3 Before / after

Final "after" values measured through
`ros2 launch module_a_localization/launch/module_a.launch.py`.

| Metric | Before fix | After fix |
|---|---|---|
| Exact terminal warning | EKF: none (silent). TF: `Invalid frame ID "imu_link" … frame does not exist` | **None.** No EKF or TF warnings while running |
| `/odometry/filtered` rate | 30.000 Hz (std dev 0.28 ms, window 306) | **29.999 Hz** (std dev 0.37 ms, window 245) |
| TF tree | `odom → base_footprint → base_link` ([before](docs/module_a/tf_tree_before.png)) | `odom → base_footprint → base_link → imu_link` ([after](docs/module_a/tf_tree_after.png)) |
| Yaw tracking (≈ +78° expected) | Frozen at ~1.2°–1.8° | **+77.4°**, largest step 0.58° |
| `/diagnostics` | ERROR: `No events recorded.` | **OK**: `…appears to be functioning properly.` |
| Forward speed (truth 0.4 m/s) | not measured at baseline | 0.4000 m/s |

**Note:** the rate was already ~30 Hz before the fix, because the EKF
publishes on its own timer even when its estimate is wrong. The fault
showed up in the *content* (frozen yaw, missing frames), not the rate.

#### A.4 Fix 1: add the missing `base_link → imu_link` transform

**Change:** publish a static identity transform `base_link → imu_link`
(see D2). Nothing else was changed.

```bash
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id imu_link
```

| Metric | Before | After fix 1 |
|---|---|---|
| Publishers on `/odometry/filtered` | 1 | 1 |
| `tf2_echo base_footprint imu_link` | `Invalid frame ID "imu_link" … frame does not exist` | `Translation: [0.000, 0.000, 0.150]` |
| TF tree | `odom → base_footprint → base_link` | `odom → base_footprint → base_link → imu_link` |
| `/odometry/filtered` rate | 30.000 Hz (std dev 0.36 ms) | 29.879 Hz (std dev 2.16 ms) |
| Duplicate / backwards timestamps | 0 / 0 | 0 / 0 |
| Yaw change (expected ~+77°) | +0.5° | −0.0°: still frozen |

**Result:** the TF error is resolved and the IMU frame now joins the tree.
Output timing is unchanged. Yaw is still frozen, so the missing IMU
transform was **not** the cause of the yaw fault. The remaining suspect is
the constant yaw = 0° in the wheel odometry (A.2), fixed in A.6.

> **Correction:** an earlier version of this entry reported that fix 1
> exposed a "60 Hz duplicate-message" fault. That result was a test
> artefact: an EKF left over from the previous run was still publishing
> on the same topic (see 2.5). The numbers above come from a clean re-run
> with exactly one publisher confirmed.

#### A.5 Fix 2: tune `sensor_timeout`

**Change:** `sensor_timeout` only (IMU transform from fix 1 kept). Three
values were tested with identical measurements:

| `sensor_timeout` | Rate | Gap min / max | Std dev | Verdict |
|---|---|---|---|---|
| 0.01 (provided) | 29.879 Hz | 32 / 67 ms | 2.16 ms | Works, with one skipped cycle |
| 0.1 | 19.999 Hz | 33 / 67 ms (alternating) | 16.70 ms | Rejected |
| **0.0333 (= 1/frequency)** | **29.999 Hz** | **33 / 34 ms** | **0.21 ms** | **Adopted** |

All three runs: 1 publisher, 0 duplicate and 0 backwards timestamps; yaw
still frozen (unrelated to this parameter).

**Why:** the filter loop runs at 30 Hz, but both sensors publish at 20 Hz,
so roughly one cycle in three has no new data. With a timeout of one
cycle or less, the filter predicts forward in those cycles and still
publishes. With a longer timeout, it waits and publishes nothing, so the
output falls to the 20 Hz sensor rate with uneven 33 / 67 ms gaps.

**Adopted value:** `0.0333`, which equals `1/frequency` and is
robot_localization's documented default. It gave the steadiest output
and states the intent explicitly instead of relying on an arbitrary
`0.01`.

**Caveat:** each value was measured in a single run; the small jitter
difference between 0.01 and 0.0333 may vary between runs. The 0.1 result
is large enough not to be noise.

#### A.6 Fix 3: stop fusing yaw from wheel odometry

**Runtime check first:** the raw `/wheel/odom` orientation is
`x 0, y 0, z 0, w 1`, a valid identity quaternion (ROS 2 messages default
`w = 1.0`), i.e. a **constant yaw of 0°**, while the odometry's own
position traces a circle at 0.2 rad/s.

**Cause:** `odom0_config` fused that constant 0° yaw with a variance of
0.02 (≈ ±8°). The EKF kept pulling yaw back to 0°, overriding the
0.2 rad/s yaw rate reported by both the odometry and the IMU.

**Change:** `odom0_config` yaw (`[5]`) `true → false`. Yaw is now driven
by yaw rate from odometry and IMU. Nothing else changed.

```yaml
odom0_config: [true,  true,  false,
               false, false, false,   # yaw no longer fused
               true,  true,  false,
               false, false, true,
               false, false, false]
```

| Metric | Before (fix 2b) | After fix 3 |
|---|---|---|
| Yaw change over ~6.7 s (expected ≈ +78°) | −0.0° (frozen) | **+77.5°** |
| Largest yaw step between messages | 0.51° | 0.58° (≈ 0.38° expected at 30 Hz) |
| Largest position step between messages | 3.6 cm | **2.0 cm** |
| Rate | 30.001 Hz (std dev 0.20 ms) | 30.001 Hz (std dev 0.26 ms) |
| Publishers / duplicate / backwards stamps | 1 / 0 / 0 | 1 / 0 / 0 |

**Result:** yaw now tracks the true heading to within 0.5° over the
window, with no jumps. Timing is unaffected.

#### A.7 Fix 4: enable `print_diagnostics` (clears the `/diagnostics` ERROR)

**AI suggestion → my decision → outcome**
- **AI suggested:** the persistent `odometry/filtered topic status:
  No events recorded.` ERROR is not a rate fault. In robot_localization
  3.8.4 (`ros_filter.cpp`), the rate counter only runs when
  `print_diagnostics` is true, and that parameter defaults to `false`.
- **Why I accepted it:** the source sets the acceptable band to
  `frequency ± 2` Hz with 10 % tolerance: 28 × 0.9 = 25.2 and
  32 × 1.1 = 35.2, which are exactly the limits our `/diagnostics` output
  showed. Meanwhile `ros2 topic hz` measured a steady 30 Hz, so the
  counter, not the topic, was the problem.
- **Outcome:**

| Metric | Before (fix 3) | After fix 4 |
|---|---|---|
| Topic status | ERROR: `No events recorded.` | **OK** |
| Filter health | (not reported) | **OK**: `The robot_localization state estimation node appears to be functioning properly.` |
| Rate | 30.000 Hz (std dev 0.24 ms) | 29.998 Hz (std dev 0.28 ms) |

Nothing else changed. Enabling diagnostics also turns on the filter's
own health reporting, which matters for an EKF that otherwise fails
silently (A.1).

#### A.8 Fix 5: stop fusing IMU forward acceleration

**AI suggestion → my decision → outcome**
- **AI suggested:** remove linear acceleration x from `imu0_config`.
- **Why I accepted it:** the IMU reports a constant +0.02 m/s² forward
  acceleration while the odometry reports a constant 0.4 m/s. Both
  cannot be true; constant speed means zero forward acceleration.
- **Outcome:** a small but measurable bias disappeared. (The AI had
  predicted no measurable change, because the odometry's zero twist
  covariance makes the filter trust it almost completely; the
  measurement showed otherwise.)

| Metric | Before (fix 4) | After fix 5 |
|---|---|---|
| Forward speed (truth 0.4 m/s) | mean 0.4003, max 0.4009 | **mean 0.4000, max 0.4000** |
| Yaw change (expected ≈ +78°) | +77.3° | +77.9° |
| Rate / diagnostics | 29.998 Hz / OK | 30.000 Hz / OK |

### Module B: Vision control

#### B.1 Baseline: the provided `Vision_control_starter.py`, unmodified

| Check | Result |
|---|---|
| `/cmd_vel` during the video | 450 messages, **all zero**: the steering error is computed and discarded (`_ = cx - (w // 2)`) |
| `/cmd_vel` after the video ends | **Nothing.** The node goes silent instead of commanding a stop; a real motor driver would keep executing the last command |
| `/manual_override` | Not implemented |

**Detector check** (green HSV mask, all 450 frames): the cube is detected
in every frame (area 1,993–9,245 px). The blue sphere (x ≈ 124 px) and
orange cylinder (x ≈ 515 px) never enter the green mask. The cube's
horizontal error spans −0.62 to +0.88 (normalised to half the image
width), with a largest frame-to-frame jump of 11.1 px.

**Video segments used for verification:**

| Time | Cube | Requirement tested |
|---|---|---|
| 4.0–7.5 s | Centred (±2 px) | Centre deadband |
| 8.5–10.5 s | Hard right (+0.88) | Turn speed reduction |
| 15 s | Video ends | 0.5 s watchdog |

#### B.2 Controller, built and measured one feature at a time

Completed node: `module_b_vision/vision_control_starter.py`. Each
feature is a parameter, so every step uses the same code and video.

| Step | Centred segment 4.2–7.4 s: steering ≠ 0 / sign flips | Sharp turn 8.5–10.5 s: speed |
|---|---|---|
| S1 proportional steering only | 96 of 96 / 3 (range −0.0056 … +0.0048 rad/s) | 0.500 m/s (no reduction) |
| S2 + centre deadband (±5 %) | **0 / 0** | 0.500 m/s |
| S3 + turn speed reduction | **0 / 0** | **0.193 min, 0.202 mean** |

In this video the cube is very still at centre, so the jitter without a
deadband is small (±0.005 rad/s) but constant: every command is non-zero
and the steering direction flips 3 times. The deadband turns it into
exact zeros.

> **Correction:** an earlier version reported "2 edge samples" for S3 and
> a mean turn speed of 0.213 m/s. Both were window-alignment artefacts
> (see 2.11); all values above use end-of-video alignment.

**Deadband with a continuous edge:** outside ±5 %, the error is rescaled
so steering starts from 0 at the boundary (error 0.06 gives 0.008 rad/s),
avoiding a jump.

**Turn slowdown:** `v = 0.5 × max(0.3, 1 − 0.7·|ω|/0.8)`.

**Limits** (outside the video's range, checked directly on the control
law): error ±1.5 gives ω = ±0.800 rad/s and v = 0.15 m/s, never exceeded.

#### B.3 Manual override and 0.5 s watchdog

| Requirement | Measurement | Result |
|---|---|---|
| `/manual_override` True | Zero Twist published from the subscriber callback | **0.9 ms** after the command; all 31 commands during override zero |
| `/manual_override` False | Autonomy resumes | Next frame (+30 ms) |
| Watchdog at end of video | Time from last frame to first stop command | **432–448 ms** (4 runs), then zero Twist continuously |

**AI suggestion → my decision → outcome**
- **AI suggested:** a frame timeout of 0.4 s checked at 20 Hz, rather
  than 0.5 s.
- **Why I accepted it:** a 0.5 s timeout checked every 50 ms could stop
  up to 0.55 s after the last frame, breaking the requirement. With
  0.4 s, the worst case is 0.4 + 0.05 = 0.45 s.
- **Outcome:** measured stops of 432–448 ms, all inside 0.5 s.
- **Design choice:** at the end of the video, the node simply stops
  receiving frames, like a failed camera, so the demo exercises the
  real watchdog path rather than a special "video ended" branch.

#### B.4 Final verification

Default parameters, default video path, two runs (one with override at
2.0 s / released at 3.0 s), end-of-video alignment.

| Requirement | Result |
|---|---|
| Limits 0.5 m/s, 0.8 rad/s | max 0.500 m/s, 0.702 rad/s (clamps verified to ±0.800 beyond video range) |
| Centre deadband | 0 non-zero steering commands, 0 flips (96 frames) |
| Turn speed reduction | 0.193 m/s min, 0.202 m/s mean in the sharp turn (vs 0.500 without) |
| Override True | zero Twist after **1.2 ms**; 31 of 31 commands zero |
| Override False | resumes after 31 ms (next frame) |
| Watchdog at end of video | stop after **447–448 ms**, then zero Twist continuously |
| Negative zero | 0 occurrences |

### Module C: Nav2 config and commander

#### C.1 Baseline: provided files, unmodified

| Check | Result |
|---|---|
| Mock server startup | `Active Planner: None`, `Active Controller: None`, `Active Footprint: None` (empty `plugin:` parses as `null`, so the mock's `'UNKNOWN'` default never applies) |
| Footprint topic | Empty polygon (`points: []`) |
| `nav2_commander_task.py` | Exits immediately, no output |
| Cancel | Ignored by the server (see 2.1) |

#### C.2 Nav2 configuration (`module_c_nav2/config/nav2_params.yaml`)

**AI suggestion → my decision → outcome**
- **AI suggested:** before writing any parameter, read the exact plugin
  and parameter names from the installed Jazzy 1.3.14 plugin XML and
  libraries, then validate the file by configuring the **real**
  `controller_server` and `planner_server`, not just the mock.
- **Why I accepted it:** Nav2 parameter names change between
  distributions, and the mock only reads three keys; it would accept a
  config that real Nav2 rejects.
- **Outcome:** both servers reached `inactive` (configured) with no
  warnings:
  - `Created controller : FollowPath of type nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
  - `Configured plugin GridBased of type SmacPlannerHybrid … not allowing unknown traversal … Using motion model: Dubin.`

| Requirement | Setting | Why |
|---|---|---|
| RPP, smooth tracking | lookahead 0.6–1.2 m, velocity-scaled; curvature regulation below 1.8 m radius | Longer lookahead = gentler curvature demands; slows before the tightest (1.2 m) turns |
| Ackermann | `use_rotate_to_heading: false`, `allow_reversing: false` | Cannot rotate in place; forward-only, matching DUBIN |
| Hybrid-A* | `SmacPlannerHybrid`, `minimum_turning_radius: 1.2`, `DUBIN` | Every primitive respects the turning radius |
| No unknown space | `allow_unknown: false` **+ global costmap `track_unknown_space: true`** | Without tracking, unknown cells are stored as free and the flag has no effect |
| Rectangular footprint | `[[0.4,0.3],[0.4,-0.3],[-0.4,-0.3],[-0.4,0.3]]` on local **and global** costmaps | Smac collision-checks against the global costmap |

#### C.3 Commander and the `/pause_nav` abort

`module_c_nav2/nav2_commander_task.py`: `BasicNavigator.followWaypoints()`
with 3 map-frame waypoints; `/pause_nav` True sends a non-blocking cancel
from the subscription callback. (`cancelTask()` spins internally and must
not be called inside a callback; `waitUntilNav2Active()` is skipped
because the mock has no lifecycle-managed `amcl`/`bt_navigator`.)

| Pause at ~3 s | Original mock | Fixed mock |
|---|---|---|
| Commander warning | +2 ms | **+1 ms** |
| Server cancel | **never** | **+3 ms** |
| Result | Mission complete, all 3 waypoints (7.55 s) | **Mission aborted, +75 ms** |
| Footprint updates | 12 messages (frozen during the goal) | continuous |

Without a pause, the fixed setup completes the mission: waypoints at
2.52 / 5.03 / 7.54 s.
