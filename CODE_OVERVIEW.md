# Code overview

How each part of the system works and how the parts talk to each other.
For the Python variables and functions one by one, see [GLOSSARY.md](GLOSSARY.md).

**Contents**

1. [The overall flow](#1-the-overall-flow)
2. [The DS-TWR protocol](#2-the-ds-twr-protocol)
3. [anchor_code — the anchor](#3-anchor_code--the-anchor)
4. [tag_code — the tag](#4-tag_code--the-tag)
5. [UDP packets](#5-udp-packets)
6. [uwb_imu_fusion.py — fusion on the PC](#6-uwb_imu_fusionpy--fusion-on-the-pc)

---

## 1. The overall flow

```mermaid
flowchart LR
    subgraph ESP_A["Anchor ×4"]
        AN[anchor_code.ino]
    end
    subgraph ESP_T["Tag"]
        UWB["loop() — core 1<br/>ranging + median"]
        IMU["imuWorker — core 0<br/>BNO055 100 Hz"]
    end
    subgraph PC["Computer"]
        RX["Receiver<br/>(network thread)"]
        FU["Fusion + FusionEKF<br/>(filter thread)"]
        DB["Dashboard2D<br/>(main thread)"]
    end
    AN <-->|"Poll / Response / Final / Report"| UWB
    UWB -->|"UDP: UWB packet"| RX
    IMU -->|"UDP: IMU packet every 40 ms"| RX
    RX -->|"push(t, event)"| FU
    FU -->|"snapshot()"| DB
```

1. The tag polls the anchors one at a time (A1 → A2 → A3 → A4 → A1 …). Each poll is a four-message DS-TWR
   exchange that yields one distance.
2. After each exchange the tag sends the computer a UWB packet. It holds the filtered distances of all
   anchors and the unfiltered (raw) distance of the anchor that was just measured.
3. In parallel, on the other core, the tag reads the BNO055 and sends IMU packets.
4. Both kinds of packet carry a timestamp from the **same clock** on the tag (`micros()`), so the computer
   can put them in the right time order before they reach the filter.

---

## 2. The DS-TWR protocol

Double-Sided Two-Way Ranging measures the signal's time of flight without synchronized clocks. Each side
only measures **differences** between its own timestamps.

```mermaid
sequenceDiagram
    participant T as Tag
    participant A as Anchor
    T->>A: Poll (stage 1) — T1 sent, T2 received
    A->>T: Response (stage 2) — T3 sent, T4 received
    T->>A: Final (stage 3) — T5 sent, T6 received
    A->>T: Report (stage 4) — carries Rb, Db
    Note over T: ToF = (Ra·Rb − Da·Db) / (Ra + Rb + Da + Db)
```

| Interval | Measured by | Formula | Variable in the code |
|---|---|---|---|
| **Ra** (round A) | tag | T4 − T1 | `t_round` |
| **Da** (reply A) | tag | T5 − T4 | `t_reply` |
| **Rb** (round B) | anchor | T6 − T3 | `t_roundB` |
| **Db** (reply B) | anchor | T3 − T2 | `t_replyB` |

The anchor sends Rb and Db to the tag inside the **Report** (bytes 4–7 and 8–11). The tag computes the time
of flight with Qorvo's asymmetric DS-TWR formula (`ds_processRTInfo()` in the library). This formula cancels
the frequency difference between the two clocks on its own. The result is in DW3000 clock units (≈ 15.65 ps),
and `convertToCM()` turns it into cm. If any of the four intervals is not positive, the function returns
`-1` (failed measurement).

Every frame carries a **sender ID**, a **destination ID** and a **stage number** (1–4). From these, each side
can tell whether a message is meant for it and whether it is the one it is waiting for.

---

## 3. anchor_code — the anchor

File: [`anchor_code/anchor_code.ino`](../anchor_code/anchor_code.ino)

The anchor is passive: it listens all the time and replies only to messages addressed to its own ID.

### 3.1 Settings

| Constant | Value | Role |
|---|---|---|
| `ANCHOR_ID` | `3` | The anchor's ID — **different on every board** (1–4) |
| `ANTENNA_DELAY` | `16450` | Antenna delay, calibrated for the hardware |
| `RESPONSE_TIMEOUT_MS` | `10` | Longest wait for the Final after sending the Response |
| `IDLE_REARM_MS` | `1000` | If nothing is heard for this long, the receiver is re-armed |
| `MAX_RETRIES` | `20` | Consecutive timeouts before a full radio re-init |

### 3.2 Helper functions

| Function | What it does |
|---|---|
| `configureRadio()` | Full DW3000 bring-up: hard reset, SPI check, IDLE check, soft reset, `init()`, antenna delay, sender ID, and finally receive mode (`standardRX()`). Returns `false` on failure. |
| `resetRadio()` | Calls `configureRadio()` again and goes back to stage 0. The whole configuration has to be rewritten, because a soft reset wipes every register. |
| `rearmRX()` | Stops whatever the receiver is doing (`forceTRXOff`), clears the flags and starts receiving again. |

### 3.3 State machine (`loop()`)

The variable `curr_stage` holds which step of the exchange the anchor is in.

| Stage | Name | What happens |
|---|---|---|
| **0** | Wait for Poll | If a frame arrived: check the destination (not for us → keep listening), check for an error frame, check that it is stage 1. If all is well, set the sender (the tag) as the destination and go to 1. On an RX error, start receiving again. If nothing was heard for `IDLE_REARM_MS`, call `rearmRX()`. |
| **1** | Send Response | Send the Response (stage 2), read T2 (Poll received) and T3 (Response sent), compute **Db = T3 − T2** and start the timeout. |
| **2** | Wait for Final | Same checks as stage 0, but expecting stage 3. On success, reset `retry_count` and go to 3. On a timeout, increment `retry_count`; above `MAX_RETRIES` do `resetRadio()`, otherwise `rearmRX()`. |
| **3** | Send Report | Read T6 (Final received), compute **Rb = T6 − T3**, send a Report with Rb and Db (`ds_sendRTInfo`) and go back to 0. |

### 3.4 Robustness

- **New Poll in the middle of an exchange**: at the start of `loop()`, if the anchor is in a stage other than 0
  and a Poll for it arrives, it drops the current exchange and serves the new Poll. This happens when the tag
  has already timed out and started over.
- **Wrong stage**: the anchor sends an error frame, so the tag gives up immediately instead of waiting for a timeout.
- **RX error**: the DW3000 turns its receiver off after an error, so the anchor turns it back on explicitly.
- **Many consecutive timeouts**: full radio re-init (`resetRadio()`).

---

## 4. tag_code — the tag

Folder: [`tag_code/`](../tag_code/)

The tag does two jobs at once, on different ESP32 cores:

- **`loop()`** (core 1): ranging with the anchors, median filter, sending UWB packets.
- **`imuWorker()`** (core 0, a FreeRTOS task): reading the BNO055 at 100 Hz, sending IMU packets.

This way I²C reads never delay the ranging, which waits for replies with a timeout of only 10 ms.

### 4.1 Settings

| Group | Constants |
|---|---|
| Network | `kWifiSsid`, `kWifiPass`, `kPcIp`, `kPcPort` (7007), `kWifiRetryMs` (5000) |
| UWB | `kTagId` (10), `kAnchorCount` (4), `kFirstAnchorId` (1), `kAntennaDelay` (16350), `kReplyTimeoutMs` (10), `kStaleMs` (500) |
| Median filter | `kMedianWindow` (30), `kMinDistCm` (0), `kMaxDistCm` (1000) |
| IMU | `kImuSda` (21), `kImuScl` (22), `kBnoAddress` (0x28), `kImuPeriodMs` (10), `kImuBatch` (4), `kImuMode` (IMUPLUS), `kImuMaxAcc` (40 m/s²), `kQuatNormTol` (0.05) |
| Protocol | `kFramePoll`…`kFrameReport` (1–4), `kRxBufferReg` (0x12), `kReportRbOfs` (0x04), `kReportDbOfs` (0x08) |
| Debug | `DEBUG_SERIAL` (0) — 1 = print the distances every cycle (lowers the ranging rate) |

The BNO055 runs in **IMUPLUS** mode: gyroscope and accelerometer, no magnetometer. Orientation is therefore
not affected by magnetic disturbances, but the angle in the horizontal plane (yaw) is arbitrary. Its relation
to the room is found later by the Python script (§6.8).

### 4.2 Data structures

| Type | Contents |
|---|---|
| `AnchorState` | Everything the tag knows about one anchor: ID, timestamps (`ts_tx`, `ts_rx`), `t_round` (Ra), `t_reply` (Da), clock offset, last raw distance (`raw_cm`), median history (`hist`), median (`median_cm`), time of the last successful measurement (`last_good_ms`), RSSI, first-path RSSI, failure counter. |
| `TwrStep` | The steps of an exchange: `SendPoll`, `WaitResponse`, `SendFinal`, `WaitReport`, `Compute`. |
| `ImuSample` | One IMU sample: time, quaternion, linear acceleration. |
| `ImuCal` | BNO055 calibration status: System, Gyro, Accel, Mag (0–3). |
| `ImuPacket` | The IMU UDP packet while it is being filled (buffer, length, sample count). |

The array `anchorTable[]` holds one `AnchorState` per anchor. `activeIdx` points to the anchor being ranged now.

### 4.3 The ranging cycle

Each call to `loop()` runs **one** step. Waiting for a reply does not block: `loop()` checks, returns, and
checks again on the next call.

```mermaid
stateDiagram-v2
    [*] --> SendPoll
    SendPoll --> WaitResponse: Poll sent, keep T1
    WaitResponse --> SendFinal: valid Response
    WaitResponse --> SendPoll: timeout / error → next anchor
    SendFinal --> WaitReport: Final sent, Ra and Da
    WaitReport --> Compute: valid Report, clock offset
    WaitReport --> SendPoll: timeout / error → next anchor
    Compute --> SendPoll: distance, UDP → next anchor
```

| Function | Role |
|---|---|
| `stepSendPoll()` | Sets the current anchor as the destination, sends the Poll, keeps **T1**. |
| `awaitFrame(stage, phase)` | Shared wait for the Response and the Report. Returns `true` only when a valid frame has arrived. |
| `stepSendFinal()` | Keeps **T4**, sends the Final, keeps **T5**, computes **Ra** and **Da**. |
| `stepCompute()` | Reads Rb and Db from the Report, computes the distance, updates the filter, sends UDP, moves to the next anchor. |
| `dropExchange(phase, reason)` | Abandons the exchange: turns the transceiver off, prints `[WARN]`, moves to the next anchor. |

The checks in `awaitFrame()`, in order:

1. Nothing yet → if `kReplyTimeoutMs` (10 ms) have passed: `dropExchange(…, "timeout")`.
2. RX error → `dropExchange(…, "RX error")`.
3. A **different** anchor replied → ignore it and keep listening (`standardRX()`); the timeout is not reset.
4. Error frame from the anchor → `dropExchange(…, "error frame")`.
5. Wrong stage → `dropExchange(…, "unexpected stage")`.
6. Otherwise → `true`.

### 4.4 From timestamps to distance

In `stepCompute()`:

1. `ds_processRTInfo(Ra, Da, Rb, Db, clk_ofs)` → time of flight (or `-1` on failure). The clock offset is
   passed in, but the modified library no longer uses it: the asymmetric formula does not need it.
2. `convertToCM()` → `raw_cm`. RSSI and first-path RSSI are read too.
3. If the measurement succeeded (`rt != -1`):
   - If the anchor was "lost" (no success for `kStaleMs` = 500 ms), the median history is cleared
     (`resetHistory()`), so values from the old and the new position don't get mixed.
   - `pushSample()`: the new value goes into a 30-slot ring buffer, and the median is computed only from values
     within 0–1000 cm. Empty slots hold `-1`, so they are ignored.

**Median filter**: it rejects isolated outliers (e.g. reflections). The price is lag: with 30 samples, the
median trails the true distance noticeably while the tag is moving. That is why the tag **also** sends the raw
value, and the Python script uses both (§6.5).

### 4.5 Sending UWB packets

At the end of every exchange that reaches `Compute`, `publishRanging()` is called only if **all** anchors have a
valid median (> 0) and a recent success (< 500 ms) — `allAnchorsReady()`. So the PC never gets a position based
on a stale distance. The packet format is in §5.

**WiFi**: if the connection drops, `publishRanging()` notices, and `wifiKeepAlive()` retries every 5 s —
**only** between exchanges, so a reconnect never breaks a measurement halfway.

### 4.6 The IMU task (`imuWorker`)

Runs every 10 ms (`vTaskDelayUntil`, i.e. a steady 100 Hz):

1. If `s` is sent from the Serial Monitor → `imuStoreOffsets()` (save the calibration).
2. Reads the quaternion (`getQuat()`) and the **linear acceleration** (gravity removed, `VECTOR_LINEARACCEL`), and records the time with `micros()`.
3. `imuSampleOk()`: rejects reads corrupted on I²C — a quaternion whose norm is more than 0.05 away from 1,
   an acceleration above 40 m/s², or NaN. Rejected samples are counted (`bad`).
4. Until calibration is complete (A < 3 or G < 3), prints a reminder every 2 s.
5. `imuAppend()`: adds the sample to the packet. Every 4 samples (40 ms), `imuFlush()` closes the packet with the
   calibration status (read at most once per second) and sends it.

The IMU sends from **its own UDP socket** (`udpImu`), because it runs in parallel with `loop()`.

**Calibration in flash**: `imuLoadOffsets()` at boot and `imuStoreOffsets()` on `s` use NVS (`Preferences`,
namespace `bno055`, key `offsets`). In IMUPLUS mode, A = 3 and G = 3 is enough.

### 4.7 Startup (`setup()`)

1. Serial at 115200, `initAnchorTable()` (IDs and empty histories).
2. `wifiConnect()` — up to 20 attempts × 0.5 s.
3. `uwbInit()` — DW3000 resets and checks, antenna delay, sender ID. If there is no SPI communication, it stops
   there (`haltForever()`).
4. `imuInit()` — I²C at 100 kHz (the BNO055 uses clock stretching), load the calibration. If the BNO055 is not
   found, the tag carries on with **UWB only**. Otherwise `imuWorker` is started on core 0.

---

## 5. UDP packets

Both kinds of packet are **one line of JSON** ending in `\n`, sent to port 7007 on the PC.

### UWB packet (after every ranging)

```json
{"tag_id":10,"upd":2,"t":123456789,
 "anchors":{
   "A1":{"distance":312.40,"raw":315.02,"rssi":-80.12,"fp_rssi":-82.40,
         "round_time":...,"reply_time":...,"clock_offset":0.000001},
   "A2":{...}, "A3":{...}, "A4":{...}}}
```

### IMU packet (every 40 ms)

```json
{"tag_id":10,
 "imu":[[t_us,qw,qx,qy,qz,ax,ay,az], ... ×4],
 "cal":[S,G,A,M],
 "bad":0}
```

| Field | Meaning | Used by the Python script? |
|---|---|---|
| `t` / `t_us` | The tag's `micros()` — a **shared clock** for UWB and IMU | yes, for time ordering |
| `upd` | Which anchor was just measured | yes — only this anchor's raw value enters the filter |
| `distance` | Median of 30 measurements (cm) | yes — UWB-only position, initialization |
| `raw` | Last unfiltered distance (cm) | yes — only for the `upd` anchor |
| `rssi`, `fp_rssi` | Total received power and first-path power (dBm) | yes — their difference indicates an obstruction (NLOS) |
| `round_time`, `reply_time`, `clock_offset` | Ra, Da, clock offset | no (diagnostics) |
| `q*` | Orientation (quaternion) | yes |
| `a*` | Linear acceleration without gravity, m/s², sensor axes | yes |
| `cal` | Calibration System/Gyro/Accel/Mag | display |
| `bad` | IMU samples rejected since boot | display |
| `tag_id` | Tag ID | no |

---

## 6. uwb_imu_fusion.py — fusion on the PC

File: [`py_script/uwb_imu_fusion.py`](../py_script/uwb_imu_fusion.py)

### 6.1 What it does

It estimates the tag's 3D position with an **Extended Kalman Filter** (EKF), in three ways:

- **Predict** with the IMU: the acceleration "pushes" position and velocity forward between UWB measurements.
- **Update** with UWB: raw ranges while moving, plus the position from the medians (at most 10 times/s).
- **Stillness**: when the tag is still, the velocity is locked to 0 and the position becomes an average of many
  UWB measurements.

The filter state has 10 elements:

| Index | Quantity | Unit |
|---|---|---|
| 0–2 | position x, y, z | cm |
| 3–5 | velocity vx, vy, vz | cm/s |
| 6–8 | accelerometer bias (constant BNO055 error) | cm/s² |
| 9 | ψ — angle between the IMU's horizontal frame and the room | rad |

The plot shows two positions for comparison: the **red** one (EKF output, UWB + IMU) and the **gray** one
(UWB only, from the medians).

### 6.2 Threads

| Thread | Code | Job |
|---|---|---|
| Network | `Receiver.listen()` | Receives UDP, checks the packets, queues events |
| Filter | `worker()` | Every 5 ms: `fusion.process_ready()` |
| Console | `status_loop()` | Prints a status line every 2 s |
| Main | `Dashboard2D.run()` | matplotlib plot (~30 frames/s) |

All threads share the `Fusion` object. Access goes through `Fusion.lock`, so the plot never reads the state
while the filter is changing it.

### 6.3 From packet to filter

```mermaid
flowchart LR
    P[UDP packet] --> H["Receiver.handle()"]
    H -->|"IMU: sample check"| PU["Fusion.push()"]
    H -->|"UWB: medians"| SM["Fusion.set_medians()"]
    H -->|"UWB: raw of upd"| PU
    PU --> TU["TimeUnwrapper<br/>micros → s"]
    TU --> Q[("heap queue<br/>by time")]
    Q -->|"process_ready()<br/>anything 0.1 s older"| PR["Fusion._process()"]
```

1. **`Receiver.handle()`** — parses the JSON.
   - IMU packet: stores `cal` and `bad`, re-checks every sample (quaternion norm, maximum acceleration) and
     sends each good sample as an `"imu"` event.
   - UWB packet: passes the medians of all anchors to `set_medians()`. For the `upd` anchor it computes
     `nlos = rssi − fp_rssi` and, if the raw distance is plausible (`valid_range()`), sends a `"uwb"` event.
2. **`Fusion.push()`** — converts `micros()` to seconds with the `TimeUnwrapper`, which also handles the 32-bit
   counter wrapping around (every ~71 minutes) and tag reboots. Events older than where the filter has already
   got to are dropped (`late`). The rest go into a priority queue (heap) sorted by time.
3. **`Fusion.process_ready()`** — takes out of the queue, in time order, everything that is at least
   `REORDER_DELAY_S` (0.1 s) older than the newest event. IMU and UWB packets come from different sockets and may
   arrive out of order; this short wait puts them back in the right order.

### 6.4 IMU event

In `_process()`:

1. **Stillness** — `_update_stillness()` (§6.9).
2. **Level frame** — `imu_to_level_frame()`: the quaternion rotates the acceleration from the sensor axes into the
   BNO055 frame, with z vertical, and converts it to cm/s². z is now correct however the tag is turned, but x and y
   still have an unknown angle ψ relative to the room.
3. If ψ is not known yet, the sample goes to the `HeadingAcquirer` (§6.8).
4. **Predict** up to the sample's time — `_predict_to()`.
5. If the tag is still: **ZUPT** (velocity = 0) and, once ψ is known, learning the accelerometer **bias** (any
   acceleration the IMU shows while still is an error).

### 6.5 UWB event

1. **Range correction** — `correct_range()`: `scale·d + offset` if `uwb_calibration.json` exists, otherwise
   `d − RANGE_BIAS_CM[anchor]`.
2. **Gray position** — `_update_gray()` (§6.7).
3. If the filter hasn't started yet → `_try_init()`: waits until medians from all anchors have been arriving for
   1 s (so the firmware's median has filled up), solves for the position and creates the `FusionEKF` with
   ψ = 0 ± 15°.
4. **Predict** up to the measurement's time.
5. **Path quality (LOS/NLOS)** — if `rssi − fp_rssi` > `LOS_BAD_DB` (8 dB), the first path is much weaker than the
   total signal, so there is probably an obstruction. That anchor's median is treated as "spoiled" for
   `NLOS_MEMORY_S`. `_los_factor()` gradually increases the measurement noise between 3 and 8 dB.
6. **`_uwb_first_range()`**:
   - **Still**: the raw range does not enter the filter. It is only used to learn each anchor's noise (deviation from
     the distance to the fixed position).
   - **Moving**: the raw range enters the filter (`update_range()`) with a noise level that depends on the anchor
     (`_anchor_sigma()`), on the LOS, and on `RAW_RANGE_SIGMA_FACTOR`. The "health" of ψ is also checked (§6.8).
   - In both cases, the **position from the medians** follows — `_median_position_update()`.
7. The height z is clamped to `[TAG_Z_MIN_CM, TAG_Z_MAX_CM]`.
8. If ψ is not known yet, the position goes to the `HeadingAcquirer` (§6.8).

**`_median_position_update()`** (at most `UWB_POS_RATE_HZ` = 10 times/s):

- Position: the gray position. Once ψ is known, it is re-solved starting from the filter's position, so that it
  continues the track instead of jumping to the "wrong" solution (§6.7).
- Uncertainty: `σ = √(UWB_POS_SIGMA_CM² + lag² + rms²)`. The **lag** estimates how far the median trails behind
  (speed × `MEDIAN_LAG_S`, or the raw − median difference) and **rms** how well the ranges fit together. If ≥ 2
  anchors have bad LOS, σ is multiplied by `UWB_POS_LOS_FACTOR`.
- **Still** and the position disagrees consistently (NIS > 9 three times in a row): the filter re-anchors to UWB
  (`_reanchor()`) and is not treated as still for 2 s.
- **Moving** and the position "jumps" far away (NIS > 25): it is ignored. This is usually an anchor that has just
  been obstructed, and the raw ranges already account for it.
- **Still**: the position uncertainty is not allowed to drop below `σ²/6` (6 = `STILL_AVERAGING_S` × 10 Hz). In
  practice the position becomes a moving average of roughly the last 6 UWB positions — steady, but not frozen.

### 6.6 The EKF (`FusionEKF`)

**Initialization**: position from UWB, velocity and bias 0. Initial uncertainty: 25 cm (position), 30 cm/s
(velocity), 30 cm/s² (bias), and σ_ψ for the angle.

**`predict(dt, a_level, still, acc_noise)`** — three cases, chosen by `_predict_to()`:

| Case | When | Model |
|---|---|---|
| Still | `still` | position += velocity·dt (velocity is ~0 thanks to ZUPT), very small noise (`STILL_ACC_NOISE_CM_S2`) |
| Constant velocity | ψ unknown, or no IMU | position += velocity·dt. The motion noise grows with how strongly the IMU says the tag is moving (`motion_level`) and is smaller on z. With no recent IMU: `NO_IMU_ACC_NOISE_CM_S2`. |
| Full IMU | ψ known | The acceleration is rotated by ψ into the room frame, the bias is subtracted, and it is integrated into velocity and position. The F matrix also holds the derivatives with respect to bias and ψ, so the filter corrects those too. |

Each prediction increases the uncertainty: `P = F·P·Fᵀ + Q`. The bias and ψ change slowly (random walk:
`BIAS_RW_CM_S2`, `HEADING_RW_DEG`).

**Updates**:

| Method | Measurement | Notes |
|---|---|---|
| `update_range()` | One raw range from one anchor | Nonlinear: `h(x) = ‖position − anchor‖`, H = unit vector towards the anchor. Rejected if NIS > `NIS_GATE` (3σ). Reflections only ever make ranges **longer**: once ψ is known, a range clearly longer than expected counts `RAW_LONG_FACTOR` times less. |
| `update_position()` | Position (x, y, z) from the medians | Linear |
| `update_zero_velocity()` | ZUPT: velocity = 0 | Only when still |
| `update_accel_bias()` | Bias = measured acceleration | Only when still and ψ is known |

All updates use the **Joseph form** for P (`(I−KH)·P·(I−KH)ᵀ + K·R·Kᵀ`), which stays numerically stable.

### 6.7 UWB-only position — `solve_position()`

Solves the 4 range equations with **weighted least squares** (`scipy.optimize.least_squares`), within bounds:
x and y slightly beyond the room, z within `[TAG_Z_MIN_CM, TAG_Z_MAX_CM]`.

- With a good starting point (`x0`), it solves from there. If the solution fits well (rms ≤ `GLOBAL_RETRY_RMS_CM`)
  and doesn't touch the height limits, it stops.
- Otherwise it searches "everywhere": 24 starting points on a grid inside the room, plus one closed-form linear
  solution, and keeps the best. If the best one touches a height limit, a solution inside the room with
  rms ≤ `INNER_SOLUTION_MAX_RMS_CM` is preferred.

**Two solutions**: when the anchors are nearly in one plane, the ranges fit two points, one on each side of that
plane. `_update_gray()` (20 times/s) keeps following the current solution. Every `ALT_CHECK_PERIOD_S` it also checks
the other solution (starting from 4 heights). If the other fits better `ALT_VOTES` times in a row, it switches to it
(the `solution switches` counter).

### 6.8 IMU-to-room angle — `HeadingAcquirer`

In IMUPLUS mode the BNO055 knows which way is "up", but not which way the room "faces". The angle ψ is found
**from motion**, by comparing the UWB track with the IMU acceleration:

1. It keeps the IMU's horizontal acceleration and the filter's x, y position for the last ~3.5 s.
2. Every `HEADING_TRY_PERIOD_S` (0.5 s), over a window of `HEADING_WINDOW_S` (3 s), it integrates the acceleration
   twice (→ displacement D(t)) and fits the model
   `p(t) = p0 + v0·t + b·t²/2 + R(ψ)·M·D(t)`
   (M = y axis mirrored or not, b = bias). For a given M the problem is **linear** in
   (p0, v0, b, cos ψ, sin ψ) and is solved directly. Small delays of the position are tried too (`HEADING_LAGS_S`).
3. A result is kept only if there was enough motion (`HEADING_MIN_EXCITATION_CM`), the fit is good
   (`HEADING_MAX_RESID_CM`), the scale is sensible (0.7–1.4) and the bias is small.
4. When `HEADING_AGREE_N` (3) windows at least 1.5 s apart agree within `HEADING_AGREE_DEG` (12°), the angle is handed
   to the filter — `_activate_direction()` — and from then on the full acceleration is used.

**Losing the angle** — `_deactivate_direction()`. The angle is treated as wrong if, while moving:
- the mean NIS of the raw ranges exceeds `HEADING_HEALTH_RAW_NIS` (over the last 60), or
- the mean NIS of the median position exceeds `HEADING_HEALTH_NIS` (over the last 20), or
- ψ drifts more than `HEADING_MAX_DRIFT_DEG` (20°) away from the value it was activated with.

The position then restarts from the gray one, velocity and bias are zeroed, and the old angle is kept
(`suspended`). After `HEADING_RESUME_S` the same angle is tried again (up to `HEADING_RESUME_TRIES` times), because
the BNO055's angle rarely changes abruptly. Meanwhile the search also starts over.

### 6.9 Stillness

`_update_stillness()` — over a `STILL_WINDOW_S` (0.5 s) window of the sensor acceleration:

| Criterion | Threshold |
|---|---|
| Standard deviation of the acceleration (maximum over the axes) | < `STILL_ACC_STD_MS2` |
| Largest deviation of a sample from the mean | < `STILL_ACC_DEV_MS2` |
| Mean acceleration vs a slow "baseline" (the BNO055's constant offset, time constant `ACC_BASELINE_TAU_S`) | < `STILL_ACC_MEAN_MS2` |
| Rotation rate (from the quaternions) | < `STILL_GYRO_DPS` |

If **all** hold continuously for 0.5 s → still. At the first sign of motion → moving immediately. All thresholds are
multiplied by `STILL_THRESHOLD_SCALE` (one factor for all of them). `--imu-check` shows these values live and which
criterion fails.

### 6.10 Safeguards and resets

| Situation | Response |
|---|---|
| 8 raw ranges rejected in a row | `_reanchor()`: the position uncertainty is widened so the filter can lock on to the measurements again |
| > 25 rejections in a row | `_reset()`: the filter starts over |
| No data for > `MAX_GAP_S` (1 s) | `_reset()` |
| The tag's clock jumped back > 5 s (reboot) | the `TimeUnwrapper` keeps time continuous, the filter starts over, and ψ is searched for from scratch |
| Stale IMU (> `IMU_STALE_S`) | prediction without the IMU |

After a `_reset()` caused by a gap (e.g. a WiFi drop), ψ is kept and tried again, because the BNO055 did not restart.
After a tag reboot, it is searched for from scratch.

### 6.11 Plot and console

- **`Dashboard2D`**: top view (X-Y) and front view (X-Z) with the anchors, the red and gray positions, a trail of the
  last 100 positions, and a box with position ± σ, speed, calibration, still/moving and angle status. Blitting
  redraws only the elements that change.
- **`Fusion.status()`** (every 2 s): STILL/MOVING, IMU and UWB rates, rejections, resets, re-anchors, solution
  switches, σ of the UWB position, calibration, corrupted samples, angle status, accelerometer bias and noise per anchor.

### 6.12 Recording, replay and IMU check

| Mode | Function | Files |
|---|---|---|
| `--log NAME` | `Receiver` (writes on every event) | `NAME_events.csv` — columns `type, t_us, anchor, d_raw, rssi, fp_rssi, qw, qx, qy, qz, ax, ay, az` |
| `--replay FILE` | `run_replay()` | Reads `NAME_events.csv`, recomputes the 30-sample median from the raw ranges, runs the same `Fusion` with no network, and writes `NAME_replay.csv` — columns `t, x, y, z, gray_x, gray_y, gray_z, still, imu_direction, heading_deg` |
| `--imu-check` | `run_imu_check()` | Every 1 s: IMU rate, calibration, corrupted samples (tag/PC) and the stillness criteria with their thresholds |

With replay, the same walk can be re-run as many times as needed with different settings, without a new
measurement. That is how filter settings are compared against each other.

### 6.13 Settings with the biggest effect

| If you want… | Adjust |
|---|---|
| To match your room | `ENVIRONMENT`, `ANCHOR_COORDS`, `TAG_Z_MIN_CM` / `TAG_Z_MAX_CM` |
| More accurate ranges | `RANGE_BIAS_CM` or `uwb_calibration.json` |
| A steadier position when standing still | `STILL_AVERAGING_S`, `UWB_POS_SIGMA_CM` |
| "Still" to trigger more / less easily | `STILL_THRESHOLD_SCALE` |
| More or less trust in the IMU while moving | `ACC_NOISE_CM_S2`, `RAW_RANGE_SIGMA_FACTOR` |
| Stricter rejection of reflections | `RAW_LONG_FACTOR`, `RAW_LONG_K`, `LOS_BAD_DB` |

The full list with values is in [GLOSSARY.md](GLOSSARY.md).
