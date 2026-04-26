# 🚁 Autonomous Drone Navigation System

A fully autonomous drone control system that follows a coloured path line, detects AprilTag markers at airport nodes, and lands precisely on target landing pads — all running on a Raspberry Pi connected to an ArduPilot flight controller.

---

## 📁 Project Structure

```
final/
├── Task_Final/               ← Active mission code (run this)
│   ├── flight.py             ← Brain: vision, line following, mission logic
│   ├── control.py            ← MAVLink flight commands
│   └── sensor.py             ← Camera stream interface
├── requirements.txt          ← Python dependencies
├── setup_env.sh              ← Environment setup script
├── info.txt                  ← SSH / SCP quick reference
└── README.md                 ← This file
```

---

## 🧠 System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                        flight.py                        │
│                                                         │
│  ┌─────────────┐   frames   ┌───────────────────────┐  │
│  │  sensor.py  │ ─────────► │  Brain.process_frame  │  │
│  │  (Camera)   │            │  (color detection,    │  │
│  └─────────────┘            │   HUD overlay)        │  │
│                             └──────────┬────────────┘  │
│                                        │ latest_frame   │
│                             ┌──────────▼────────────┐  │
│                             │   Brain.line_follow   │  │
│                             │   (PID line tracker,  │  │
│                             │    AprilTag detect)   │  │
│                             └──────────┬────────────┘  │
│                                        │ velocity cmds  │
│                             ┌──────────▼────────────┐  │
│                             │     control.py        │  │
│                             │  (MAVLink / ArduPilot)│  │
│                             └───────────────────────┘  │
│                                                         │
│  Flask web server (:5000) streams annotated video feed  │
└─────────────────────────────────────────────────────────┘
```

---

## ⚙️ Dependencies & Setup

### Python Packages

```txt
opencv-python-headless
numpy
Flask
pymavlink
```

Install on the Raspberry Pi:
```bash
pip install pymavlink numpy opencv-python-headless flask
```

Or using the setup script:
```bash
bash setup_env.sh
```

### System Packages (Raspberry Pi / Debian)
```bash
apt-get install -y libxcb1 libglib2.0-0
```

---

## 🚀 Running the Mission

### 1. Deploy files to the Pi
```bash
# Copy entire project folder to Raspberry Pi
scp -P 2222 -r final/ net@10.10.10.168:/home/net/workspace/final
```

### 2. SSH into the Pi
```bash
ssh net@10.10.10.168 -p 2222
# password: net9085
```

### 3. Run the mission
```bash
cd /home/net/workspace/final/Task_Final
python3 flight.py
```

### 4. Watch the live video feed
Open a browser on your computer and go to:
```
http://10.10.10.168:5000/
```
This shows a real-time annotated view of what the drone camera sees, including the line mask, PID error arrows, HUD data, and AprilTag detection overlays.

---

## 🎯 Mission Configuration

In `flight.py`, at the top of the file:

```python
# Set which airport country codes to visit
# Format: [country1, country2] — use 0 if only one target
Airports = [2]        # Visit only airport country 2
# Airports = [1, 2]   # Visit both airports 1 and 2
```

The `Airports` list drives the entire mission. The drone will follow lines, read AprilTag IDs, and land at each safe country in this list.

---

## 🏷️ AprilTag ID Format

AprilTag IDs encode airport information as a **3-digit number**:

```
Tag ID = XYZ

X → Country code        (1–9)
Y → Safety status       (1 = Safe, 0 = Unsafe)
Z → Number of reachable paths from this node (1, 2, or 3)
```

**Example:**
```
Tag ID = 212
  Country   = 2
  Status    = Safe (1)
  Reachable = 2 paths
```

Tags are scanned **once only** — results are cached in memory to avoid re-reading the same node.

---

## 🛣️ Mission Logic Flow

```
START
  │
  ▼
Set GUIDED mode → Arm motors → Takeoff to 1.0m
  │
  ▼
Start camera thread → Wait for first frame
  │
  ▼
┌─────────────────────────────────────────┐
│  MAIN LOOP (while targets_remaining)    │
│                                         │
│  1. Reset PID state                     │
│  2. line_follow() → returns tag_id      │
│     • Follows red line on ground        │
│     • Detects AprilTag when close       │
│                                         │
│  3. Parse tag: country / status / paths │
│                                         │
│  4. If tag is a target AND safe:        │
│     → _center_on_box() → precise land  │
│     → Remove from targets_remaining     │
│     → Takeoff again if more targets     │
│                                         │
│  5. Navigate based on reachable paths:  │
│     • 3 paths → Right-hand rule turn    │
│     • 2 paths → Left (anticlockwise)    │
│     • 1 path  → 180° U-turn            │
│                                         │
│  6. Push forward through intersection   │
│     → loop back to step 1              │
└─────────────────────────────────────────┘
  │
  ▼
land() → Mission summary printed
```

---

## 🔧 Module Reference

### `control.py` — MAVLink Flight Controller

**Connection:**
- Protocol: MAVLink v2 over UDP
- Listen address: `udp:0.0.0.0:14550`
- Coordinate frame: NED (North–East–Down) / Body-Offset for velocity

| Method | Description |
|---|---|
| `set_mode(mode)` | Switch flight mode (e.g. `'GUIDED'`) |
| `arm_motors()` | Arm with confirmation loop (3s timeout) |
| `is_armed()` | Read HEARTBEAT armed flag |
| `get_current_yaw()` | Read yaw from ATTITUDE message (degrees 0–360) |
| `takeoff(altitude)` | Precision proportional climb to target altitude |
| `turn_yaw(degrees)` | Rotate by relative degrees at 15°/s |
| `land()` | Momentum-kill hover → NAV_LAND → wait for disarm |
| `set_velocity(vx, vy, vz, yaw_rate)` | Body-frame velocity command |
| `move_with_velocity(vx, vy, vz, duration)` | Timed body-frame velocity move |

**Takeoff parameters (accuracy-tuned):**

| Parameter | Value | Notes |
|---|---|---|
| Initial NAV_TAKEOFF alt | 0.3 m | Gentle ground-effect exit |
| Airborne threshold | 0.15 m | Checks `GLOBAL_POSITION_INT` |
| Climb speed (max) | 0.08 m/s | Proportional P=0.25 |
| Altitude tolerance | 0.03 m (3 cm) | ±3cm precision |
| Hover-lock after takeoff | 3.0 s (30 iterations) | Zero velocity hold |
| Yaw turn speed | 15°/s | MAV_CMD_CONDITION_YAW |
| Yaw turn buffer | +2.0 s | Extra wait after turn |
| Pre-land momentum kill | 1.5 s (15 iterations) | Before issuing NAV_LAND |
| Altitude poll rate | 0.3 s | During landing monitoring |

---

### `sensor.py` — Camera Interface

The `Camera` class streams video in a background daemon thread and calls a callback for every frame.

**Connection sources tried in order:**
1. `tcp://127.0.0.1:9000`
2. `http://127.0.0.1:9000/stream.mjpg`
3. `http://127.0.0.1:9000/?action=stream`
4. `http://127.0.0.1:9000`
5. `udp://127.0.0.1:9000`
6. `/dev/video0` (direct USB/Pi camera fallback)

| Method | Description |
|---|---|
| `start_thread(callback)` | Starts background capture; calls `callback(frame)` per frame |
| `stop_thread()` | Signals stop and joins thread (2s timeout) |
| `is_running()` | Returns True if thread is active |

---

### `flight.py` — Brain (Vision + Mission Logic)

#### `Brain` class

All intelligence lives here. It owns one `Control` and one `Camera` instance.

**Frame processing — `process_frame(frame)`**
- Resizes incoming frames to **480×360** (full frame, no ROI)
- Detects contours for colours: `red`, `blue`, `green`, `yellow` using HSV ranges
- Draws corner-bracket bounding boxes, semi-transparent fill, centre crosshair
- Saves annotated display to `_latest_display` and raw frame to `_latest_frame`

**HSV Color Ranges:**

| Color | H range | S range | V range | Notes |
|---|---|---|---|---|
| Red (low) | 0–10 | 80–255 | 80–255 | Wraps around 0° |
| Red (high) | 160–179 | 80–255 | 80–255 | Combined with low |
| Blue | 90–130 | 80–255 | 80–255 | — |
| Green | 35–85 | 60–255 | 60–255 | — |
| Yellow | 15–45 | 40–255 | 60–255 | — |

---

#### `line_follow()` — PID Line Follower

Follows the **red line** on the ground using the downward camera. Uses full 480×360 frame — no ROI crop. Returns the `tag_id` when an AprilTag with sufficient area is detected, `'FAILSAFE'` if line is lost too long, or `None` on timeout.

**Startup sequence:**
1. Gentle forward nudge: `0.10 m/s` for `1.0s`
2. Stabilisation hover: `3 seconds` at zero velocity

**PID Constants:**

| Constant | Value | Controls |
|---|---|---|
| `KP_YAW` | 0.045 | Yaw proportional gain |
| `KD_YAW` | 0.018 | Yaw derivative gain |
| `KP_LAT` | 0.0425 | Lateral (strafe) proportional gain |
| `KD_LAT` | 0.0025 | Lateral derivative gain |
| EMA alpha | 0.25 | Smoothing factor (lower = smoother) |
| Yaw dead zone | ±5.0° | Ignore tiny angle errors |
| Lateral dead zone | ±10 px | Ignore tiny positional errors |
| Max yaw rate | 0.50 rad/s | Capped for accuracy |
| Max lateral vy | ±0.08 m/s | Capped for accuracy |
| Initial straight time | 7.0 s | No yaw correction for first 7s |
| Yaw ramp-up time | 2.5 s | Gradual yaw authority after straight phase |

**Line detection thresholds:**
- Minimum contour area: **400 px²**
- Minimum line thickness (minAreaRect): **10 px**

**Line-lost recovery — 4 phases:**

| Phase | Frame Range | Behaviour | Speed |
|---|---|---|---|
| 1 — Hover | 1–30 | Full stop, zero velocity | 0 m/s |
| 2 — Rotate scan | 31–120 | Slow yaw rotation to scan for line | 0.12 rad/s |
| 3 — Strafe search | 121–200 | Left-biased strafe (35 frames left @ 0.07, 15 frames right @ 0.05) | ±0.04–0.07 m/s |
| 4 — Creep forward | 201–380 | Slow forward creep | 0.04 m/s |
| Reset | 381+ | Reset PID, flip search direction | — |
| **Failsafe** | **>600** | Emergency return 'FAILSAFE' | — |

> **Left bias:** The drone starts strafing LEFT first (`search_direction = -1`) and spends 70% of each strafe cycle going left because the line is more likely to be on that side.

---

#### `_center_on_box()` — Precision Landing Alignment

Phase 1: Centers over the AprilTag or white landing pad square using PD + EMA control.
Phase 2: Straight vertical descent with no lateral corrections.

**Alignment constants:**

| Parameter | Value | Notes |
|---|---|---|
| Lock threshold X | 20 px | Tighter than standard |
| Lock threshold Y | 20 px | — |
| Stable frames needed | 15 | Must hold lock before descending |
| P-gain (lat & fwd) | 0.0008 | Very gentle corrections |
| D-gain (lat & fwd) | 0.0006 | Damping |
| Max velocity | 0.05 m/s | Slow, precise |
| EMA alpha | 0.08 | Very smooth (low alpha) |
| Phase 1 timeout | 25 s | Generous alignment window |

**Descent profile:**

| Altitude | Descent speed |
|---|---|
| > 1.50 m | 0.40 m/s |
| 0.80–1.50 m | 0.30 m/s |
| 0.40–0.80 m | 0.12 m/s |
| < 0.40 m | 0.06 m/s |
| ≤ 0.15 m | Hold down @ 0.4 m/s for 4.5s, then stop |

---

#### Navigation — Intersection Handling

When an AprilTag is decoded with `Z` reachable paths:

**3 paths — Crossroad (Right-Hand Rule):**
1. Stop and scan for visible path angles
2. Prioritise rightward paths (40°–140°)
3. Fall back to straight, then best available
4. Push forward `0.10 m/s` for `2.0s` to clear intersection

**2 paths — Continuation (Left/Anticlockwise):**
1. Stop and scan for visible path angles
2. Prioritise leftward/negative-angle paths
3. If only right paths visible, convert to negative equivalent (e.g. +90° → -270°)
4. Push forward `0.10 m/s` for `2.0s`

**1 path — Dead End:**
1. Turn 180°
2. Push forward `0.10 m/s` for `2.0s`

---

## 📡 Interfaces

### MAVLink (Flight Controller)

| Detail | Value |
|---|---|
| Protocol | MAVLink v2 |
| Transport | UDP |
| Listen address | `udp:0.0.0.0:14550` |
| Coordinate frame | NED (North–East–Down) |
| Velocity frame | `MAV_FRAME_BODY_OFFSET_NED` |
| Arming | `arducopter_arm()` |
| Takeoff | `MAV_CMD_NAV_TAKEOFF` |
| Landing | `MAV_CMD_NAV_LAND` |
| Yaw | `MAV_CMD_CONDITION_YAW` |
| Velocity | `SET_POSITION_TARGET_LOCAL_NED` |

### Camera Stream

The `Camera` class (sensor.py) tries multiple protocols automatically:

| Protocol | URL |
|---|---|
| TCP | `tcp://127.0.0.1:9000` |
| HTTP MJPEG | `http://127.0.0.1:9000/stream.mjpg` |
| HTTP action | `http://127.0.0.1:9000/?action=stream` |
| HTTP plain | `http://127.0.0.1:9000` |
| UDP | `udp://127.0.0.1:9000` |
| USB fallback | `/dev/video0` |

### Live Web Feed (Flask)

| Detail | Value |
|---|---|
| Port | `5000` |
| Index page | `http://<pi-ip>:5000/` |
| Video stream | `http://<pi-ip>:5000/video_feed` |
| Format | MJPEG multipart stream |
| Frame rate | ~20 fps (50ms sleep) |

The web feed shows annotated frames with:
- Colour detection bounding boxes and labels
- Red line mask overlay (green tint)
- Line centre tracking arrow
- PID HUD (error, yaw rate, lateral velocity)
- AprilTag detection outlines and IDs
- Recovery phase status text

---

## 🔍 AprilTag Detection

- **Dictionary:** `DICT_APRILTAG_36H11` (standard ArUco family)
- **Landing trigger area:** ≥ 20,000 px² (drone is directly overhead)
- When a tag is detected with sufficient area the drone stops, stores velocity to zero, and returns the tag ID to the mission loop

---

## 🐛 Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| `FAILED to connect to any stream` | Camera server not running | Check camera server process on Pi |
| Motors won't arm | Not in GUIDED mode | Ensure `set_mode('GUIDED')` succeeds |
| Drone spins after takeoff | Yaw PID too aggressive | Lower `KP_YAW` / `KD_YAW` |
| Line never detected | Wrong HSV range or altitude | Check red HSV values; fly at ~1m |
| Tag not triggering land | Drone too high / tag too small | Check `_tag_land_area` threshold (20000 px²) |
| `libxcb` error | Missing system lib | `apt-get install -y libxcb1` |
| Import errors (cv2 etc.) | Wrong Python env | Run with `python3`, check `pip3` env |



---

## 🔗 References

- [MAVLink Protocol](https://mavlink.io/en/)
- [ArduPilot MAVLink Commands](https://ardupilot.org/dev/docs/mavlink-commands.html)
- [pymavlink Docs](https://mavlink.io/en/mavgen_python/)
- [OpenCV ArUco Docs](https://docs.opencv.org/4.x/d9/d6a/group__aruco.html)
- [AprilTag 36h11 Family](https://github.com/AprilRobotics/apriltag)
