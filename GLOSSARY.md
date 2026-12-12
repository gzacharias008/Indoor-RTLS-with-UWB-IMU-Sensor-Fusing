# Glossary — `uwb_imu_fusion.py`

The key terms, constants, variables, functions and classes of
[`py_script/uwb_imu_fusion.py`](../py_script/uwb_imu_fusion.py), each with a short explanation.
How everything fits together is described in [CODE_OVERVIEW.md](CODE_OVERVIEW.md#6-uwb_imu_fusionpy--fusion-on-the-pc).

**Units**: distances in **cm**, time in **s** (unless the name says `_MS` or `_us`), angles inside the filter in
**rad**. The suffix of a name tells you its unit: `_CM` = cm, `_S` = s, `_MS2` = m/s², `_CM_S2` = cm/s²,
`_DEG` = degrees, `_DPS` = degrees/s, `_DB` = dB, `_HZ` = times per second.

**Contents**

1. [Key terms](#1-key-terms)
2. [The filter state](#2-the-filter-state)
3. [Tuning constants](#3-tuning-constants)
4. [Variables](#4-variables)
5. [Functions](#5-functions)
6. [Classes and methods](#6-classes-and-methods)
7. [Common local variable names](#7-common-local-variable-names)

---

## 1. Key terms

| Term | Meaning |
|---|---|
| **EKF** (Extended Kalman Filter) | A Kalman filter for nonlinear models. Here, the range to an anchor and the rotation by ψ are nonlinear. |
| **State** `x` | The vector the filter estimates (10 elements, see §2). |
| **Covariance** `P` | How uncertain the filter is about each element (and how they correlate). The square root of its diagonal is the "± σ". |
| **Predict** | Moves the state forward in time with the motion model; uncertainty grows (`Q`). |
| **Update** | Corrects the state with a measurement; uncertainty shrinks. |
| **Innovation** `y` | Measurement minus what the filter predicted. |
| **NIS** (Normalized Innovation Squared) | `y² / S`: how "unlikely" a measurement is, in units of σ². About 1 = normal, 9 = 3σ. |
| **Gate** | Rejecting a measurement whose NIS is above a limit (`NIS_GATE`, `POS_GATE_NIS_MOVING`). |
| **Joseph form** | A way of updating `P` (`(I−KH)·P·(I−KH)ᵀ + K·R·Kᵀ`) that stays numerically stable. |
| **ZUPT** (Zero-velocity Update) | When the tag is still, the filter "measures" velocity = 0. |
| **Accelerometer bias** | A constant error of the accelerometer. The filter estimates it and subtracts it. |
| **ψ (psi) / heading** | The angle about the vertical axis between the BNO055's horizontal frame and the room. |
| **Mirror** | If the room frame is "left-handed" relative to the IMU's, the sign of the acceleration's y component is flipped. |
| **Level frame** | The acceleration rotated with the quaternion so that z is vertical; x and y still have an unknown angle ψ. |
| **Raw range** | An anchor's latest unfiltered distance (`raw` field). Fast but noisy. |
| **Median** | The median of the last 30 distances, computed by the firmware (`distance` field). Steady but lagging. |
| **Gray position** | UWB-only position (from the medians, no IMU). Shown in the plot for comparison. |
| **Red position** | The EKF output (UWB + IMU). |
| **LOS / NLOS** | Line-of-sight (clear direct path) / non-line-of-sight (obstructed). |
| `rssi − fp_rssi` | Total received power minus first-path power (dB). A large difference → the direct path is weak → probably obstructed. |
| **Median lag** | How far the median trails the true distance while the tag is moving. |
| **Re-anchor** | Widening the position uncertainty so the next UWB measurements "pull" the filter, without losing velocity, bias and angle. |
| **Reset** | A full restart of the filter from the UWB measurements. |
| **Excitation** | How much "useful" motion a window contains for finding ψ. With the tag still, or moving in a straight line at constant speed, the angle cannot be found. |

---

## 2. The filter state

`FusionEKF.x` — 10 elements:

| Index | Symbol | Quantity | Unit |
|---|---|---|---|
| `x[0:3]` | x, y, z | position in the room | cm |
| `x[3:6]` | vx, vy, vz | velocity | cm/s |
| `x[6:9]` | bias_ax, bias_ay, bias_az | accelerometer bias in the room frame | cm/s² |
| `x[9]` | ψ | IMU-to-room angle | rad, in [−π, π) |

`FusionEKF.P` — a 10 × 10 matrix with the uncertainty of the above, in the same order.

---

## 3. Tuning constants

Defined at the top of the file. The most common changes are in sections 3.1 and 3.2.

### 3.1 Room and network

| Constant | Value | What it does |
|---|---|---|
| `NETWORK_CONFIG` | `{"host": "0.0.0.0", "port": 7007}` | Where the script listens for UDP. `0.0.0.0` = on all network interfaces. The port must match the tag's. |
| `ENVIRONMENT` | `{"width": 693, "height": 700, "depth": 270}` | Room size (cm): X, Y and ceiling height. Bounds for the position solver and the plot. |
| `ANCHOR_COORDS` | `{1: [...], 2: [...], ...}` | Measured `[x, y, z]` position of each anchor (cm), keyed by its ID. |
| `TAG_Z_MIN_CM` | `-5.0` | Lower height limit for the tag. The position solver and the filter are clamped to it. |
| `TAG_Z_MAX_CM` | `250.0` | Upper height limit for the tag. Must be less than the room height. |

### 3.2 Range correction

| Constant | Value | What it does |
|---|---|---|
| `CALIBRATION_FILE` | `"uwb_calibration.json"` | Calibration file (next to the script). If it exists, it takes priority. |
| `RANGE_BIAS_CM` | `{1: -14.2, 2: -12.1, 3: -21.7, 4: -14.6}` | Constant correction per anchor when there is no calibration file: `d_corrected = d − RANGE_BIAS_CM[anchor]`. |

### 3.3 UWB-only position (solver)

| Constant | Value | What it does |
|---|---|---|
| `INIT_WAIT_S` | `1.0` | How long medians from all anchors must keep arriving before the filter starts (so the firmware's median has filled up). |
| `GLOBAL_RETRY_RMS_CM` | `6.0` | If the solution near the previous position has an rms above this, search the whole room. |
| `GLOBAL_RETRY_PERIOD_S` | `2.0` | A whole-room search for the gray position happens at most once per this interval. |
| `INNER_SOLUTION_MAX_RMS_CM` | `8.0` | A solution inside the room is preferred over one stuck at a height limit, if its rms is at most this. |
| `ALT_CHECK_PERIOD_S` | `0.5` | How often the "other" solution is checked (two solutions exist when the anchors are nearly in one plane). |
| `ALT_BETTER_RATIO` | `0.8` | The other solution counts as better if its rms is below 0.8 × the current one. |
| `ALT_VOTES` | `3` | This many consecutive checks in favor of the other solution → switch to it. |

### 3.4 UWB in the filter

| Constant | Value | What it does |
|---|---|---|
| `UWB_POS_SIGMA_CM` | `3.0` | Base uncertainty of the position from the medians, when everything is fine. |
| `UWB_POS_RATE_HZ` | `10.0` | How many times per second the median position enters the filter. |
| `MEDIAN_LAG_S` | `0.55` | Lag of the 30-sample median. Lag in cm = speed × this. |
| `LAG_DECAY` | `0.7` | How fast the lag measured from the raw − median difference is "forgotten" (per update). |
| `RANGE_SIGMA_CM` | `8.0` | Initial noise of one raw range, until the filter has learned each anchor's noise. |
| `RANGE_SIGMA_MIN_CM` | `3.0` | Lower limit for the per-anchor noise. |
| `RANGE_SIGMA_MAX_CM` | `40.0` | Upper limit for the per-anchor noise. |
| `RAW_RANGE_SIGMA_FACTOR` | `2.0` | While moving, raw-range noise is multiplied by this. Larger = less weight on the raw ranges. |
| `RAW_LONG_FACTOR` | `6.0` | A raw range much **longer** than expected (a likely reflection) counts this many times less in σ. Only applies once ψ is known. 1 = disabled. |
| `RAW_LONG_K` | `0.5` | "Much longer" = innovation above this many σ. |
| `NIS_GATE` | `9.0` | A raw range with NIS above this (3σ) is rejected. |
| `POS_DISAGREE_NIS` | `9.0` | While still: a median position with NIS above this counts as a disagreement. |
| `POS_DISAGREE_COUNT` | `3` | This many disagreements in a row (≈ 0.3 s) → the filter moves to the UWB position. |
| `STILL_HOLDOFF_S` | `2.0` | After such a correction, the tag is not treated as still for this long. |
| `POS_GATE_NIS_MOVING` | `25.0` | While moving: a median position with NIS above this is ignored. |
| `Z_TRUST_AFTER_S` | `5.0` | The two z factors below only apply once ψ has been active for at least this long. |
| `Z_UWB_GAIN_MOVING` | `1.0` | While moving: how much the raw ranges correct z (a multiplier on the Kalman gain). 1 = normal, 0.5 = half. |
| `Z_MEDIAN_SIGMA_FACTOR_MOVING` | `1.0` | While moving: multiplier on σ_z of the median position. Larger = z is held more by the IMU. |

### 3.5 Path quality (LOS / NLOS)

| Constant | Value | What it does |
|---|---|---|
| `LOS_GOOD_DB` | `3.0` | `rssi − fp_rssi` up to this → clear path, full weight. |
| `LOS_BAD_DB` | `8.0` | From this up → probably obstructed. In between, the weight drops gradually. |
| `NLOS_SIGMA_FACTOR` | `4.0` | Maximum multiplier on a raw range's noise under bad LOS. |
| `NLOS_MEMORY_S` | `1.2` | After bad LOS, the anchor's median is treated as spoiled for this long (about the length of the median window). |
| `UWB_POS_LOS_FACTOR` | `3.0` | If ≥ 2 anchors had bad LOS recently, σ of the median position is multiplied by this. |

### 3.6 IMU-to-room angle (heading)

| Constant | Value | What it does |
|---|---|---|
| `HEADING_WINDOW_S` | `3.0` | Length of the motion window in which the angle is searched for. |
| `HEADING_TRY_PERIOD_S` | `0.5` | How often an attempt is made. |
| `HEADING_LAGS_S` | `(0.0, 0.05, 0.1, 0.15, 0.2)` | Possible delays of the position relative to the IMU that are tried. |
| `HEADING_MIN_EXCITATION_CM` | `4.0` | Minimum "useful" motion in the window. With less, the attempt is skipped. |
| `HEADING_BIAS_PRIOR_CM_S2` | `15.0` | Expected size of the bias. Keeps the bias small in the fit, so it doesn't "explain" all of the motion. |
| `HEADING_MAX_RESID_CM` | `6.0` | How well (rms) the UWB track and the integrated acceleration must match. |
| `HEADING_AGREE_N` | `3` | This many windows must give the same angle… |
| `HEADING_AGREE_DEG` | `12.0` | …within this many degrees… |
| `HEADING_AGREE_SPACING_S` | `1.5` | …and be at least this far apart in time (otherwise they share almost the same data). |
| `HEADING_HEALTH_NIS` | `8.0` | While moving: mean NIS of the median position above this… |
| `HEADING_HEALTH_COUNT` | `20` | …over the last this many updates (2 s) → the angle is treated as wrong. |
| `HEADING_HEALTH_RAW_NIS` | `5.0` | While moving: mean NIS of the raw ranges above this… |
| `HEADING_HEALTH_RAW_N` | `60` | …over the last this many → the angle is treated as wrong. |
| `HEADING_MAX_DRIFT_DEG` | `20.0` | If ψ changes this much since it was found → it was wrong. |
| `HEADING_RESUME_S` | `2.0` | After the angle is lost, the same angle is retried after this long… |
| `HEADING_RESUME_TRIES` | `2` | …up to this many times in a row. After that, only the search from scratch remains. |
| `HEADING_RW_DEG` | `0.5` | How fast ψ may change in the filter (degrees per √s). |

### 3.7 Motion and IMU noise

| Constant | Value | What it does |
|---|---|---|
| `ACC_NOISE_CM_S2` | `40.0` | BNO055 acceleration noise on x and y when the IMU is fully used. Smaller = more trust in the IMU. |
| `ACC_NOISE_Z_CM_S2` | `40.0` | Same for z. |
| `MOTION_ACC_NOISE_BASE_CM_S2` | `30.0` | Before ψ is found: base motion noise when barely moving. |
| `MOTION_ACC_NOISE_GAIN` | `1.5` | …plus this many times the measured motion intensity (cm/s²). |
| `MOTION_ACC_NOISE_MAX_CM_S2` | `1000.0` | …capped at this. |
| `VERTICAL_ACC_NOISE_MAX_CM_S2` | `150.0` | Maximum motion noise on z (the tag moves less vertically). |
| `NO_IMU_ACC_NOISE_CM_S2` | `500.0` | Motion noise when there is no recent IMU data (simple constant-velocity model). |
| `BIAS_RW_CM_S2` | `2.0` | How fast the bias may change (per √s). |
| `IMU_MAX_ACC_MS2` | `40.0` | An IMU sample with acceleration above this is rejected as corrupted. |
| `IMU_QUAT_NORM_TOL` | `0.05` | A sample whose quaternion norm is further than this from 1 is rejected. |
| `IMU_STALE_S` | `0.2` | If the last IMU sample is older than this, the prediction is done without the IMU. |

### 3.8 Stillness

| Constant | Value | What it does |
|---|---|---|
| `STILL_THRESHOLD_SCALE` | `1.0` | One factor for all stillness thresholds. Larger = "still" more easily. |
| `STILL_WINDOW_S` | `0.5` | Window length, and how long it must stay calm to count as still. |
| `STILL_ACC_STD_MS2` | `0.10` | Threshold on the standard deviation of the acceleration (per axis) in the window. |
| `STILL_ACC_DEV_MS2` | `0.40` | Threshold on how far any sample is from the mean. |
| `STILL_ACC_MEAN_MS2` | `0.10` | Threshold on the difference between the mean acceleration and the slow "baseline". |
| `STILL_GYRO_DPS` | `10.0` | Threshold on the rotation rate (degrees/s). |
| `ACC_BASELINE_TAU_S` | `5.0` | Time constant of the "baseline" (the BNO055's constant acceleration offset). |
| `ZUPT_SIGMA_CM_S` | `1.0` | How tightly the velocity is locked to 0 when still. |
| `STILL_ACC_NOISE_CM_S2` | `2.0` | Motion noise when still. Smaller = steadier position. |
| `STILL_AVERAGING_S` | `0.6` | When still, the position is roughly the average of the UWB positions over this interval. |
| `STILL_REANCHOR_SIGMA_CM` | `10.0` | How much the position uncertainty is widened on a re-anchor. |

### 3.9 Safeguards, timing and event order

| Constant | Value | What it does |
|---|---|---|
| `REORDER_DELAY_S` | `0.10` | Events are processed once they are this much older than the newest one, so IMU and UWB go in in the right order. |
| `REJECT_REANCHOR_COUNT` | `8` | This many rejected raw ranges in a row → re-anchor. |
| `MAX_CONSECUTIVE_REJECTS` | `25` | More than this in a row → filter reset. |
| `MAX_GAP_S` | `1.0` | A data gap longer than this → filter reset. |
| `REBOOT_JUMP_S` | `5.0` | If the tag's time goes back by more than this, a reboot is assumed. |

### 3.10 Plot and console

| Constant | Value | What it does |
|---|---|---|
| `DISPLAY_SMOOTHING_S` | `0.0` | Smoothing of the red dot in the plot **only** (0 = none). Does not change the filter. |
| `FRAME_INTERVAL_MS` | `33` | How often (ms) the plot is redrawn (~30 frames/s). |
| `TRAIL_LENGTH` | `100` | How many past positions the trail shows. |
| `STATUS_PERIOD_S` | `2.0` | How often the status line is printed. |

---

## 4. Variables

### 4.1 Global

| Variable | Holds |
|---|---|
| `RANGE_CAL` | `{anchor: (scale, offset)}` from `uwb_calibration.json`. Empty if there is no file. |

### 4.2 `Fusion` — the system state

**Event queue and time**

| Variable | Holds |
|---|---|
| `lock` | Lock for access from several threads. |
| `queue` | Priority queue (heap) of `(t, seq, kind, payload)` entries, sorted by time. |
| `seq` | Running number: breaks ties in time so arrival order is kept. |
| `unwrap` | The `TimeUnwrapper` that converts the tag's `micros()` to seconds. |
| `newest_t` | Time of the newest event that has arrived. |
| `t_filter` | The time the filter has advanced to. |

**Filter and measurements**

| Variable | Holds |
|---|---|
| `anchors` | `{ID: np.array([x, y, z])}` — the anchor positions. |
| `ekf` | The `FusionEKF`, or `None` before initialization / after a reset. |
| `last_imu` | `(t, a_level)` — the latest IMU sample in the level frame (for prediction). |
| `latest_median` | `{anchor: median}` as received in the latest UWB packet (uncorrected). |
| `latest_raw` | `{anchor: raw}` — the latest corrected raw range of each anchor. |
| `innov` | `{anchor: deque(80)}` — recent deviations of the raw ranges while still. Each anchor's noise is derived from these. |
| `nlos_until` | `{anchor: time}` — until when the anchor's median is treated as spoiled because of bad LOS. |
| `rejects_in_row` | Consecutive rejected raw ranges. |
| `ref_pos` | The last median position that entered the filter. |
| `median_pos_sigma` | σ of the last median position (for the console). |
| `pos_disagree` | Consecutive disagreements between the UWB position and the filter while still. |
| `lag_cm` | Estimate of how far the median trails behind (cm). |
| `last_pos_update_t` | When the last median position entered the filter (for the 10 Hz limit). |
| `last_uwb_t`, `uwb_dt` | Time of the last raw range, and an estimate of the interval between UWB measurements. `uwb_dt` is computed but not used anywhere else. |

**Gray position (UWB only)**

| Variable | Holds |
|---|---|
| `gray_prev` | The last gray position `[x, y, z]`, or `None`. |
| `gray_rms` | Its rms (how well the ranges fit). |
| `last_gray_t` | When it was last computed (limit: 20 times/s). |
| `medians_since` | Since when medians from all anchors have been arriving (for `INIT_WAIT_S`). |
| `last_alt_t`, `alt_votes` | Check of the "other" solution: when it last ran and how many consecutive votes it has. |
| `last_global_t` | `{key: time}` — when the last whole-room search ran. |

**Stillness**

| Variable | Holds |
|---|---|
| `still` | `True` when the tag is considered still. |
| `calm_since` | Since when it has been continuously calm (or `None`). |
| `motion_window` | `deque` of `(t, sensor acceleration, quaternion)` over the last `STILL_WINDOW_S`. |
| `acc_baseline` | Slow average of the acceleration — the BNO055's constant offset. |
| `last_imu_t` | Time of the last IMU sample (for `acc_baseline`). |
| `motion_level` | How intense the motion is right now (m/s²). Sets the motion noise before ψ is found. |
| `still_metrics` | The values of the stillness criteria (`acc_std`, `acc_dev`, `acc_mean_shift`, `rot_dps`), for `--imu-check`. |

**IMU-to-room angle**

| Variable | Holds |
|---|---|
| `heading` | The `HeadingAcquirer` that searches for the angle. |
| `dir_active` | `True` when the angle is known and the full acceleration is used. |
| `mirror` | Whether the IMU's y axis is mirrored relative to the room. |
| `activated_t`, `activated_psi` | When, and with what value, the angle was activated. |
| `health` | `deque(20)` of median-position NIS values while moving (angle health). |
| `raw_health` | `deque(60)` of raw-range NIS values while moving (angle health). |
| `suspended` | `{"t", "psi", "mirror", "tries"}` — the lost angle, kept so it can be retried. `None` if there is none. |

**Diagnostics**

| Variable | Holds |
|---|---|
| `stats` | Counters: `imu`, `uwb`, `rej`, `late` (reset on every status line), `resets`, and, once they happen, `heading_found`, `heading_resumed`, `heading_lost`, `reanchor`, `switch`, `pos_gate`. |
| `imu_cal` | The latest calibration status `(S, G, A, M)` from the tag. |
| `imu_bad` | `{"tag": …, "pc": …}` — corrupted IMU samples rejected by the tag and by the PC. |

### 4.3 Other classes

| Class.variable | Holds |
|---|---|
| `FusionEKF.x`, `FusionEKF.P` | State and uncertainty (see §2). |
| `TimeUnwrapper.ref_us`, `ref_s` | The newest `micros()` seen and the matching time in s. |
| `TimeUnwrapper.restarted` | `True` after a tag reboot (read by `_reset()`). |
| `HeadingAcquirer.imu` | `deque` of `(t, ax, ay)` — horizontal acceleration, cm/s². |
| `HeadingAcquirer.pos` | `deque` of `(t, x, y)` — the filter's position (up to 25 times/s). |
| `HeadingAcquirer.results` | Candidate angles `(psi, mirror, b, t)` from recent windows. |
| `Receiver.active` | `False` = stop (ends the threads). |
| `Receiver.log`, `log_file` | The CSV writer and file for `--log`. |
| `Dashboard2D.trail` | `deque(TRAIL_LENGTH)` of the latest red positions. |

---

## 5. Functions

| Function | Returns | What it does |
|---|---|---|
| `load_range_calibration()` | `bool` | Loads `uwb_calibration.json` into `RANGE_CAL`. Warns if the file was made with different anchor positions. |
| `valid_range(d)` | `bool` | Whether a range is plausible: > 0 and less than the room diagonal + 2 m. |
| `correct_range(anchor_id, d)` | `float` | Corrected range: `scale·d + offset` if there is a calibration, otherwise `d − RANGE_BIAS_CM`. |
| `wrap_angle(a)` | `float` | Angle in the interval [−π, π). |
| `quat_to_matrix(w, x, y, z)` | 3×3 matrix | Rotation matrix from a quaternion (sensor axes → BNO055 frame). |
| `imu_to_level_frame(q, acc_ms2)` | `np.array(3)` | Sensor acceleration (m/s²) → level frame in cm/s² (z vertical). |
| `apply_mirror(a, mirror)` | `np.array(3)` | Flips the sign of y if `mirror`. |
| `_solve_from(start, A, d, sw, lb, ub)` | `(position, cost)` | One `least_squares` run from one starting point, within the bounds. |
| `solve_position(ranges, anchors, env, weights, x0, allow_global)` | `(position, rms)` | Position from one range per anchor. Starts from `x0` if given; otherwise (or if that fit is poor) it tries many starting points. Prefers solutions inside the room. |
| `run_replay(path, out_path, quiet)` | `(fusion, array of positions)` | Re-runs the fusion on a `--log` recording and writes `_replay.csv`. |
| `run_imu_check(receiver, fusion)` | — | IMU diagnostics every 1 s (`--imu-check` mode). |
| `worker()` | — | Inside `__main__`: filter thread, `process_ready()` every 5 ms. |
| `status_loop()` | — | Inside `__main__`: console thread, prints `fusion.status()`. |

---

## 6. Classes and methods

### `FusionEKF` — the Kalman filter

| Method | What it does |
|---|---|
| `__init__(pos, psi0, sigma_psi)` | New filter at position `pos`, with velocity and bias 0 and angle `psi0 ± sigma_psi`. |
| `room_accel(a_level)` | Rotates the acceleration by ψ, from the IMU's level frame into the room frame. |
| `predict(dt, a_level, still, acc_noise)` | Prediction over `dt`: still / constant velocity / full IMU. Grows `P`. |
| `_linear_update(H, y, R)` | Shared Kalman step for linear measurements (Joseph form). |
| `update_zero_velocity(sigma)` | ZUPT: velocity = 0. |
| `update_position(pos, sigma)` | Position measurement (x, y, z), with one σ or a separate one per axis. |
| `update_accel_bias(a_level, sigma)` | While still: the measured acceleration is bias. |
| `update_range(anchor, z, sigma, long_factor, z_gain)` | One raw range. Returns `(accepted, NIS)`. Rejects it if NIS > `NIS_GATE`. |

### `TimeUnwrapper` — the tag's clock

| Method | What it does |
|---|---|
| `__call__(t_us)` | `micros()` → seconds since the first packet. Handles the 32-bit counter wrapping around (every ~71 minutes), out-of-order packets and tag reboots. |

### `HeadingAcquirer` — finding ψ

| Method | What it does |
|---|---|
| `add_imu(t, a_xy)` | Keeps the horizontal acceleration of the last ~3.5 s. |
| `add_pos(t, xy)` | Keeps the filter's x, y position (up to 25 times/s). |
| `_fit_window()` | Fits the UWB track against the double-integrated acceleration for every delay and mirror option. Returns the best `(rms, psi, mirror, scale, b, excite)` or `None`. |
| `step(t)` | One attempt (at most every 0.5 s). Returns `(psi, sigma, mirror, b)` once enough windows agree, otherwise `None`. |
| `reset()` | Forgets the candidate angles. |

### `Fusion` — the core of the system

**Input**

| Method | What it does |
|---|---|
| `push(t_us, kind, payload)` | (network thread) Queues an `"imu"` or `"uwb"` event with the tag's time. |
| `set_medians(med)` | (network thread) Stores the medians from the latest UWB packet. |
| `process_ready(flush)` | (filter thread) Processes, in time order, everything at least `REORDER_DELAY_S` older than the newest event (`flush=True`: everything). |

**Processing**

| Method | What it does |
|---|---|
| `_process(t, kind, payload)` | One event into the filter. IMU: stillness, predict, ZUPT, bias. UWB: correction, gray position, initialization, predict, LOS, updates, height limits, angle search. |
| `_predict_to(t)` | Predicts up to time `t`, choosing the right mode for the IMU and angle status. |
| `_try_init(t)` | Starts the filter once medians from all anchors have been arriving for `INIT_WAIT_S`. |
| `_reset(reason)` | Discards the filter. Keeps the angle for a retry, unless the tag rebooted. |
| `_update_stillness(t, q, acc)` | Decides whether the tag is still (4 criteria over a 0.5 s window). |
| `_quat_angle_deg(q1, q2)` | Rotation angle between two quaternions (degrees). |

**UWB**

| Method | What it does |
|---|---|
| `_uwb_first_range(t, anchor_id, z, los_factor)` | One raw range. Still: learns the anchor's noise. Moving: updates the filter and checks the angle. Then calls `_median_position_update()`. |
| `_median_position_update(t)` | The median position as a measurement, with σ that grows with speed. Handles disagreement while still and the gate while moving. |
| `_update_gray(t)` | Computes the gray position (up to 20 times/s) and checks the "other" solution. |
| `_global_allowed(t, key)` | `True` at most once per `GLOBAL_RETRY_PERIOD_S`. |
| `_anchor_sigma(a)` | The anchor's noise: 1.4826 × the median of the absolute deviations (a robust estimate of σ), within `RANGE_SIGMA_MIN_CM`…`RANGE_SIGMA_MAX_CM`. With fewer than 20 samples: `RANGE_SIGMA_CM`. |
| `_los_factor(nlos_db)` | Noise multiplier: 1 for a clear path, up to `NLOS_SIGMA_FACTOR` when obstructed. |
| `_count_reject(ok)` | Counts consecutive rejections: re-anchor at 8, reset above 25. |
| `_reanchor(sigma_cm)` | Widens the position uncertainty to at least `sigma_cm`. |

**Angle**

| Method | What it does |
|---|---|
| `_activate_direction(psi, sigma, mirror, b_xy, resumed)` | The angle was found: puts it in the filter, sets bias = −b and switches on full use of the IMU. |
| `_deactivate_direction(reason)` | The angle is treated as wrong: full IMU use stops, the position restarts from the gray one, and the angle is kept for a retry. |
| `_z_trust_imu()` | `True` once the angle has been active for at least `Z_TRUST_AFTER_S`. |

**Output**

| Method | What it does |
|---|---|
| `snapshot()` | For the plot: a copy of the state (position, velocity, bias, ψ, σ, calibration, still, angle) and the gray position. |
| `status(period)` | The console status line. Resets the rate counters. |

### `Receiver` — network input

| Method | What it does |
|---|---|
| `listen()` | Network thread loop: receives UDP on the `NETWORK_CONFIG` port. A packet may hold several lines. |
| `handle(line)` | One JSON line → events for `Fusion`. Ignores broken packets and, with `--log`, writes to the CSV. |
| `_flush_log()` | Flushes the recording to disk every 0.5 s, so it isn't lost if the program closes abruptly. |

### `Dashboard2D` — the plot

| Method | What it does |
|---|---|
| `__init__(fusion)` | Builds the top view (X-Y) and front view (X-Z) with the anchors. |
| `update(_)` | One frame: takes a `snapshot()` and moves the dots, trail and text. |
| `run()` | Starts the animation and shuts down cleanly when the window is closed. |

---

## 7. Common local variable names

| Name | Meaning |
|---|---|
| `t` | Time in s (from the tag's clock, via `TimeUnwrapper`) |
| `t_us` | Time in µs, as received from the tag (`micros()`) |
| `dt` | Prediction time step (s) |
| `q` | Quaternion `(w, x, y, z)` |
| `acc` | Acceleration in the sensor axes (m/s²) |
| `a_level` | Acceleration in the level frame (cm/s²) |
| `d_raw`, `z` | Raw range before / after correction (in `update_range`, `z` is the measurement, not the height) |
| `nlos_db` | `rssi − fp_rssi` (dB) |
| `med` | `{anchor: corrected median}` |
| `pos`, `rms` | Position from `solve_position()` and how well it fits |
| `sigma`, `sig` | Standard deviation of measurement noise (one value or per axis) |
| `H`, `y`, `S`, `K`, `R`, `F`, `Q` | The Kalman matrices: measurement, innovation, innovation covariance, gain, measurement noise, transition, process noise |
| `nis` | Normalized Innovation Squared |
| `e` | Shorthand for `self.ekf` |
