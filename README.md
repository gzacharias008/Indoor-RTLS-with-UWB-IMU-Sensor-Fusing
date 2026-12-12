# Indoor RTLS with UWB and IMU Sensor Fusion

A real-time locating system (RTLS) for indoor spaces. A mobile node, the **tag**, measures its distance to
fixed **anchors** using Ultra-Wideband (DW3000, Double-Sided Two-Way Ranging). It also reads orientation
and acceleration from a **BNO055** IMU. Both go over WiFi/UDP to a computer, where an
**Extended Kalman Filter** written in Python fuses UWB and IMU and shows the position live in a top view
and a front view.

Diploma thesis — Georgios Zacharias.

---

## How it works

```mermaid
flowchart LR
    subgraph Anchors["Anchors (ESP32 + DW3000)"]
        A1[A1]
        A2[A2]
        A3[A3]
        A4[A4]
    end
    TAG["Tag<br/>ESP32 + DW3000 + BNO055"]
    PC["PC<br/>uwb_imu_fusion.py"]
    A1 & A2 & A3 & A4 <-->|UWB DS-TWR| TAG
    TAG -->|"WiFi / UDP :7007<br/>JSON (UWB + IMU)"| PC
    PC --> V["Position plot<br/>(top view X-Y, front view X-Z)"]
```

- **Anchors**: listen for the tag's messages and reply to them. Each anchor has its own ID.
- **Tag**: ranges with each anchor in turn and filters the distances with a median of the last 30
  measurements. After every measurement it sends a UDP packet, as long as every anchor has a recent value.
  A separate task reads the BNO055 at 100 Hz and sends IMU packets every 40 ms.
- **PC**: `uwb_imu_fusion.py` puts the UWB and IMU data in time order and runs them through a 10-state EKF:
  position, velocity, accelerometer bias, and the IMU-to-room angle. The plot shows two positions for
  comparison: the **red** one (UWB + IMU) and the **gray** one (UWB only).

Full details for each part: [docs/CODE_OVERVIEW.md](docs/CODE_OVERVIEW.md).

---

## Repository layout

| Path | Contents |
|---|---|
| [`anchor_code/anchor_code.ino`](anchor_code/anchor_code.ino) | Anchor firmware (ESP32 + DW3000) |
| [`tag_code/`](tag_code/) | Tag firmware (ESP32 + DW3000 + BNO055) |
| [`py_script/uwb_imu_fusion.py`](py_script/uwb_imu_fusion.py) | UWB + IMU fusion (EKF), live plot, recording and replay |
| [`library/`](library/) | DW3000 Arduino library (third-party, with local fixes — see [below](#dw3000-library)) |
| [`docs/`](docs/) | Documentation: code overview and glossary of the Python script |
| [`LICENSE`](LICENSE) | GNU GPL v3.0 |

---

## Hardware

| Part | Qty | Notes |
|---|---|---|
| ESP32 with DW3000 | 5 | 4 anchors + 1 tag. DW3000 SPI pins: CS = GPIO4, RST = GPIO27 (`library/DW3000Constants.h`) |
| BNO055 | 1 | On the tag. SDA → GPIO21, SCL → GPIO22, VIN → 3V3, GND → GND, I²C address `0x28` |
| Computer | 1 | On the same WiFi network as the tag |

---

## Software

**Firmware** (Arduino IDE):
- ESP32 board support (Boards Manager → *esp32*).
- From the Library Manager: **Adafruit BNO055** and **Adafruit Unified Sensor** (with their dependencies).
- The DW3000 library from this repo: copy the three files in `library/` into a `DW3000` folder inside your
  Arduino libraries folder (e.g. `Documents/Arduino/libraries/DW3000/`).

**Python** (3.x):

```bash
pip install numpy scipy matplotlib
```

---

## Configuration

### 1. Anchors — `anchor_code/anchor_code.ino`

Every anchor needs a **different** `ANCHOR_ID` (1, 2, 3, 4). Change the ID and upload the sketch to each board.

```cpp
#define ANCHOR_ID 3
#define ANTENNA_DELAY 16450   // calibrated for this hardware
```

### 2. Tag — `tag_code/`

In the parameters section at the top of the file:

| Constant | Sets |
|---|---|
| `kWifiSsid`, `kWifiPass` | The WiFi network |
| `kPcIp`, `kPcPort` | IP of the computer running the Python script, and the UDP port (default `7007`) |
| `kAnchorCount`, `kFirstAnchorId` | Number of anchors and the ID of the first one (1, 2, 3, …) |
| `kTagId` | Tag ID (default `10`) |

The computer must always get the same IP (e.g. a DHCP reservation on the router).

### 3. Python — `py_script/uwb_imu_fusion.py`

In the `SETUP VALUES` section at the top of the file:

| Variable | Sets |
|---|---|
| `ENVIRONMENT` | Room size in cm (`width`, `height`, `depth` = ceiling height) |
| `ANCHOR_COORDS` | Measured `[x, y, z]` position of each anchor, in cm |
| `RANGE_BIAS_CM` | Constant range correction per anchor (used when there is no `uwb_calibration.json`) |
| `NETWORK_CONFIG` | UDP port — must match the tag's `kPcPort` |

The computer's firewall must allow incoming UDP on port 7007.

---

## Running

1. Power the anchors first, then the tag.
2. Start the script:

```bash
cd py_script
python uwb_imu_fusion.py
```

| Command | What it does |
|---|---|
| `python uwb_imu_fusion.py` | Live mode: position plot, plus a status line in the console every 2 s |
| `python uwb_imu_fusion.py --log test1` | Same as above, and also records every IMU sample and every range to `test1_events.csv` |
| `python uwb_imu_fusion.py --replay test1_events.csv` | Re-runs the fusion on a recording, without the tag, and writes the positions to `test1_replay.csv` |
| `python uwb_imu_fusion.py --imu-check` | IMU diagnostics: sample rate, calibration, corrupted samples, and why the tag counts as still or moving |

At first the filter uses the IMU only to tell **whether** the tag is moving. After the tag has moved for a
few seconds, the angle between the IMU and the room is found (message `[IMU] Heading found`). From then on,
the full acceleration is used.

### BNO055 calibration

With the tag connected to the Serial Monitor (115200 baud), the tag prints its calibration status `S G A M`.
Move the tag around and let it rest until **A = 3** and **G = 3**, then send `s`. The offsets are saved to
flash and loaded automatically on every boot.

---

## Documentation

- [docs/CODE_OVERVIEW.md](docs/CODE_OVERVIEW.md) — how each piece of code works and how the pieces talk to each other.
- [docs/GLOSSARY.md](docs/GLOSSARY.md) — glossary of the main variables, constants, functions and classes in `uwb_imu_fusion.py`.

---

## DW3000 library

The `library/` folder contains the **DW3000_Arduino** library by Philipp Hafkemeyer
([Fhilb/DW3000_Arduino](https://github.com/Fhilb/DW3000_Arduino), GPL-3.0). It is not part of my work;
I only made a few local fixes, listed at the top of `library/DW3000.cpp`.

---

## License

GNU General Public License v3.0 — see [LICENSE](LICENSE).
