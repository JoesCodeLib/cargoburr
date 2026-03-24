# Cone Following System — v1 Documentation

**Vehicle:** Henes T870 TANK | **LiDAR:** Livox Mid360 | **FC:** Pixhawk 6x (Ackermann) | **OS:** Ubuntu 22.04 + ROS2 Humble

---

## Table of Contents

1. [Codebase Overview](#1-codebase-overview)
2. [One-Time Setup](#2-one-time-setup)
3. [Running SITL (Gazebo Simulation)](#3-running-sitl-gazebo-simulation)
4. [Running on Real Hardware](#4-running-on-real-hardware)
5. [Parameter Tuning Guide](#5-parameter-tuning-guide)
6. [What to Edit for Common Scenarios](#6-what-to-edit-for-common-scenarios)
7. [Verification Checklist](#7-verification-checklist)
8. [Troubleshooting](#8-troubleshooting)

---

## 1. Codebase Overview

### Package structure

```
~/oAvoid_ws/src/
├── px4_msgs/                    ← PX4 ROS2 message definitions (release/1.17)
├── Livox-SDK2/                  ← C library for Livox hardware (build & install)
├── livox_ros_driver2/           ← ROS2 driver: publishes /livox/lidar
│
├── cone_following/              ← MAIN PACKAGE (Python)
│   ├── cone_following/
│   │   ├── cone_detector.py     ← PointCloud2 → cone centroids
│   │   ├── path_planner.py      ← Cone positions → Pure Pursuit steering
│   │   ├── px4_interface.py     ← PX4 arm/offboard/speed/steer via DDS
│   │   └── cone_following_node.py ← Main ROS2 node (20 Hz loop)
│   ├── launch/
│   │   ├── cone_following.launch.py   ← REAL HARDWARE
│   │   └── sitl_sim.launch.py         ← SIMULATION
│   └── config/
│       ├── params.yaml          ← All tunable parameters
│       ├── sitl_params.yaml     ← Simulation overrides
│       └── bridge_config.yaml   ← Gazebo ↔ ROS2 bridge config reference
│
└── cone_following_sim/          ← SIMULATION ASSETS (CMake)
    ├── models/
    │   ├── orange_cone/         ← Orange traffic cone SDF model
    │   └── rover_ackermann_lidar/ ← Rover + Livox Mid360 LiDAR model
    ├── worlds/
    │   └── cone_course.sdf      ← Generated Gazebo world (118 cones)
    └── scripts/
        └── generate_course.py   ← Regenerates the world file
```

### How data flows

```
[Livox Mid360 LiDAR]
        │  /livox/lidar  (sensor_msgs/PointCloud2, 10 Hz)
        ▼
[cone_detector.py]
  1. Rotate points -90° (lidar_yaw_offset_deg) → base_link frame
  2. Height filter (removes ground and above-cone points)
  3. Distance filter (0.3–15 m ahead, ±6 m lateral)
  4. Voxel downsample (0.05 m grid)
  5. Euclidean clustering (KD-tree, 0.15 m tolerance)
  6. Geometry filter (cone-shaped bounding box)
        │  /cone_detections  (PoseArray)
        ▼
[path_planner.py]
  1. Classify cones: y > 0 → left wall, y < 0 → right wall
  2. Find midpoints between left/right cone pairs
  3. Select midpoint nearest to look-ahead distance (3.0 m)
  4. Pure Pursuit formula → steering angle → normalised [-1, +1]
  5. No cones for 2 s → stop signal
        │  steer_norm, should_stop
        ▼
[px4_interface.py]
  State machine: INIT → PREFLIGHT → ARMING → FOLLOWING → STOPPING → STOPPED
  Publishes at 20 Hz:
    /fmu/in/offboard_control_mode  (velocity=True)
    /fmu/in/rover_speed_setpoint   (speed_body_x in m/s)
    /fmu/in/rover_steering_setpoint (normalised_steering_setpoint, -1=L, +1=R)
    /fmu/in/rover_attitude_setpoint (NaN — prevents stale hierarchy override)
    /fmu/in/rover_rate_setpoint     (NaN — prevents stale hierarchy override)
        │  uXRCE-DDS (UDP port 8888 / serial TELEM2)
        ▼
[Pixhawk 6x]  →  ESC/servo  →  T870 TANK
```

### LiDAR mount correction

The Mid360 is physically turned **90° to the right** (cable constraint):
when the car faces North, the LiDAR faces East. Correction applied in
`cone_detector.py` before any other processing:

```
base_x = lidar_y    ← LiDAR Y (North-facing, the LiDAR's left) becomes base_link X (forward)
base_y = -lidar_x   ← LiDAR X (East-facing) negated = West = base_link Y (left)
```

Verified: `lidar(0, 5, 0)` → `base(5, 0, 0)` ✓ (cone 5 m ahead)

---

## 2. One-Time Setup

### A. System packages (requires sudo, run once)

```bash
# Micro XRCE-DDS Agent (bridges PX4 ↔ ROS2)
sudo snap install micro-xrce-dds-agent --edge

# Gazebo ↔ ROS2 bridge (simulation only)
sudo apt install ros-humble-ros-gz-bridge ros-humble-ros-gz-sim
```

### B. Build Livox-SDK2 (required for real hardware)

```bash
cd ~/oAvoid_ws/src/Livox-SDK2
mkdir build && cd build
cmake .. && make -j$(nproc)
sudo make install
```

### C. Build the ROS2 workspace

```bash
cd ~/oAvoid_ws
source /opt/ros/humble/setup.bash

# Build in dependency order
colcon build --packages-select px4_msgs --symlink-install
colcon build --packages-select livox_ros_driver2 cone_following_sim --symlink-install
colcon build --packages-select cone_following --symlink-install

source install/setup.bash
```

> Add `source ~/oAvoid_ws/install/setup.bash` to your `~/.bashrc` so you
> don't have to source it every terminal.

### D. PX4 rover firmware (real hardware only)

The Pixhawk 6x needs custom **rover firmware** (not the default multicopter build):

```bash
cd ~/PX4-Autopilot
make px4_fmu-v6x_rover        # builds rover-specific firmware
# Flash via QGroundControl: Firmware > Custom firmware > select .px4 file
```

Then in QGroundControl:
1. **Airframe** → Generic Rover Ackermann
2. **Actuators** → assign motor and steering servo outputs
3. Set key parameters:
   - `RA_WHEEL_BASE`: measure your T870 TANK wheelbase in metres
   - `RA_MAX_STR_ANG`: maximum steering angle in degrees (start with 25°)
   - `RO_MAX_THR_SPEED`: speed at full throttle (m/s)

---

## 3. Running SITL (Gazebo Simulation)

Open **4 terminals**, all sourced with:
```bash
source ~/oAvoid_ws/install/setup.bash
```

### Terminal 1 — PX4 SITL + Gazebo

```bash
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=51000 \
PX4_GZ_WORLD=cone_course \
PX4_SIM_MODEL=rover_ackermann_lidar \
make px4_sitl gz_rover_ackermann
```

Wait until you see `[px4] Ready for takeoff!` (it means ready, even for rovers).

> **First run only:** Gazebo will download models from the internet (~30 s).
> The rover_ackermann_lidar model will be auto-symlinked from your workspace
> by the launch file in Terminal 3.

### Terminal 2 — uXRCE-DDS Agent

```bash
MicroXRCEAgent udp4 -p 8888
```

Leave running. You'll see `[Agent] [info] create session` when PX4 connects.

### Terminal 3 — Cone following (SITL mode)

```bash
ros2 launch cone_following sitl_sim.launch.py
```

This automatically:
- Symlinks models (`orange_cone`, `rover_ackermann_lidar`) into `~/.simulation-gazebo/models/`
- Symlinks `cone_course.sdf` into `~/.simulation-gazebo/worlds/`
- Starts the Gazebo ↔ ROS2 LiDAR bridge
- Publishes the static TF for the LiDAR frame
- Starts `cone_following_node`

### Terminal 4 — RViz (optional but recommended)

```bash
rviz2
```

In RViz, add these displays:
| Type | Topic |
|------|-------|
| PointCloud2 | `/livox/lidar` |
| MarkerArray | `/cone_markers` |
| PoseArray | `/cone_detections` |
| Marker | `/cone_target_marker` |

Set **Fixed Frame** to `base_link`.

---

## 4. Running on Real Hardware

### Prerequisites

Make sure the Pixhawk 6x has rover firmware flashed and is configured
(see Section 2D). The Livox Mid360 must be powered and connected via Ethernet.

### Terminal 1 — uXRCE-DDS Agent

**Serial (TELEM2 port):**
```bash
MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600
```

**Ethernet (if configured in PX4 parameters):**
```bash
MicroXRCEAgent udp4 -p 8888
```

Check your PX4 `UXRCE_DDS_CFG` parameter to see which interface is active.

### Terminal 2 — Full cone following launch

```bash
source ~/oAvoid_ws/install/setup.bash
ros2 launch cone_following cone_following.launch.py
```

This starts: Livox driver → LiDAR TF → cone following node.

**With a custom Livox config file:**
```bash
ros2 launch cone_following cone_following.launch.py \
  livox_config:=/path/to/your/MID360_config.json
```

### Expected startup sequence

```
[cone_following_node] ConeFollowingNode started — waiting for LiDAR data
[cone_following_node] PX4Interface created — waiting for heartbeat
[cone_following_node] PX4 heartbeat received — starting preflight stream
[cone_following_node] Arming and switching to OFFBOARD
[cone_following_node] Armed — starting cone following
```

If the vehicle doesn't arm, check [Troubleshooting](#8-troubleshooting).

---

## 5. Parameter Tuning Guide

All parameters live in:
**`src/cone_following/config/params.yaml`** (real hardware)
**`src/cone_following/config/sitl_params.yaml`** (simulation overrides)

### LiDAR mount

| Parameter | Default | When to change |
|-----------|---------|----------------|
| `lidar_yaw_offset_deg` | `-90.0` | If the sensor is mounted at a different angle. -90 = faces right. 0 = faces forward. |
| `lidar_height` | `0.5` | **Measure physically.** Height of sensor above ground in metres. Too low → ground points contaminate detection. Too high → misses short cone tops. |

### Cone detection

| Parameter | Default | When to change |
|-----------|---------|----------------|
| `cone_detect_range` | `15.0 m` | Reduce if you get false positives from distant objects. Increase for faster-moving vehicle. |
| `cluster_tolerance` | `0.15 m` | Increase if cones aren't detected (sparse scan). Decrease if nearby cones merge into one cluster. |
| `cluster_min_pts` | `5` | Reduce if far cones don't get enough points to form a cluster. |
| `cone_width_min/max` | `0.05–0.45 m` | Widen if cones are missed. The real competition cone is ~0.3 m wide. |
| `cone_height_min/max` | `0.08–0.65 m` | Adjust if ground clutter is being detected as cones. |

### Path planning

| Parameter | Default | When to change |
|-----------|---------|----------------|
| `look_ahead_dist` | `3.0 m` | **Key tuning parameter.** Increase for smoother path at higher speed. Decrease for tighter turns. Too high → cuts corners. Too low → oscillates. |
| `lane_half_width` | `0.75 m` | Half the lane width (1.5 m / 2). Reserved for future use — currently declared but not active in classification logic (cones are split purely on y > 0 / y < 0). |
| `no_cone_stop_sec` | `2.0 s` | Seconds with no cones before stopping. Increase if the sensor briefly loses sight of cones in tight turns. |
| `single_wall_margin` | `0.5 m` | How far to steer away from a wall when only one side is visible. |

### Vehicle geometry

| Parameter | Default | When to change |
|-----------|---------|----------------|
| `wheel_base` | `0.35 m` | **Measure physically** on the T870 TANK (rear axle to front axle). Critical for Pure Pursuit accuracy. |
| `max_steer_deg` | `25.0°` | **Must match `RA_MAX_STR_ANG` in PX4.** If these disagree, the vehicle over- or under-steers. |

### Speed control

| Parameter | Default | When to change |
|-----------|---------|----------------|
| `max_speed` | `2.0 m/s` | Max forward speed. Competition limit is 8 km/h ≈ 2.2 m/s. Start with 1.0 m/s and increase once tracking is confirmed. |
| `min_speed_fraction` | `0.25` | Minimum speed as a fraction of `max_speed` (applied at full steering). 0.25 = never slower than 25% of max speed. |
| `steer_speed_k` | `1.2` | How aggressively to slow down on turns. `speed = max_speed × max(min_frac, 1 - k × |steer|)`. Increase to slow more on corners. |
| `stop_ramp_sec` | `2.0 s` | Time to decelerate from full speed to zero at course end. |

### Recommended first-run values (conservative)

```yaml
# In params.yaml — safe first-test values
max_speed: 1.0
look_ahead_dist: 2.0
no_cone_stop_sec: 3.0
cluster_tolerance: 0.20
```

---

## 6. What to Edit for Common Scenarios

### Change the competition course in simulation

Edit and re-run the generator:
```bash
# Edit course geometry in this file:
nano src/cone_following_sim/scripts/generate_course.py
# Key variables at the top: LANE_HALF_WIDTH, CONE_SPACING, TURN_RADIUS

# Regenerate:
python3 src/cone_following_sim/scripts/generate_course.py
# Then rebuild:
colcon build --packages-select cone_following_sim --symlink-install
```

### Change LiDAR mount position

In `src/cone_following/launch/cone_following.launch.py`, find the
`static_transform_publisher` block and change the x/y/z values:
```python
# x=forward offset, y=lateral offset, z=height above base_link
'0.1', '0.0', '0.5',  # ← adjust these
```
Also update `lidar_height` in `params.yaml` to match the new z value.

### Change the LiDAR topic name

If your Livox driver publishes on a different topic:
1. In `cone_following_node.py` line ~72: change `'/livox/lidar'`
2. In `sitl_sim.launch.py` `remappings`: change the source topic

### Add GPS-based stop zone

In `path_planner.py`, the `update()` method returns `should_stop=True` only
when cones disappear for `no_cone_stop_sec` seconds. To add a GPS-based stop:
1. Subscribe to `/fmu/out/vehicle_local_position` in `cone_following_node.py`
2. Pass the position to a modified `PathPlanner.update()` call
3. Check if the vehicle is within a GPS-defined finish zone

### Increase detection distance for faster speed

```yaml
# params.yaml
cone_detect_range: 20.0     # detect further ahead
look_ahead_dist: 5.0        # look further ahead for planning
no_cone_stop_sec: 3.0       # more tolerance for coverage gaps
```

### Simulate a different course shape

`generate_course.py` exposes two building blocks:
- `generate_straight(start_x, start_y, heading, length, ...)` — straight sections
- `generate_arc(centre_x, centre_y, radius, ..., sweep, ...)` — curved sections

`sweep` is in radians: `-π/2` = 90° right turn, `+π/2` = 90° left turn.
Compose them in `build_course()` to match any layout.

---

## 7. Verification Checklist

### SITL verification (do this before real hardware)

```bash
# Check LiDAR data is arriving at 10 Hz
ros2 topic hz /livox/lidar

# Check cones are being detected (should see x/y positions)
ros2 topic echo /cone_detections

# Check speed command is non-zero when following
ros2 topic echo /fmu/in/rover_speed_setpoint

# Check steering is responding to turns
ros2 topic echo /fmu/in/rover_steering_setpoint

# Check PX4 armed state
ros2 topic echo /fmu/out/vehicle_status --once | grep arming_state
# arming_state: 2 = ARMED

# Test stop condition: in Gazebo, move all cones out of view
# Vehicle should decelerate and stop within ~4 seconds
```

### Real hardware verification

```bash
# 1. Check DDS bridge is working (topics appear)
ros2 topic list | grep fmu

# 2. Check LiDAR driver is publishing
ros2 topic hz /livox/lidar   # expect ~10 Hz

# 3. DRY RUN without arming: check steering commands make sense
#    (with RC kill switch active to prevent movement)
ros2 topic echo /fmu/in/rover_steering_setpoint
```

---

## 8. Troubleshooting

### Vehicle doesn't arm

- Check `MicroXRCEAgent` is running and shows `create session`
- Verify `ros2 topic list | grep fmu` shows PX4 topics
- PX4 may refuse to arm in offboard without RC pre-arm. Set:
  `COM_RC_IN_MODE = 1` (RC transmitter not required)
- Check `ros2 topic echo /fmu/out/vehicle_status` for `pre_flight_checks_pass`

### LiDAR data not arriving

- For **real hardware**: check Livox Mid360 is powered (Ethernet LED lit)
  and confirm IP address matches the driver config
- For **simulation**: check `ros2 topic hz /livox/lidar` — if 0 Hz,
  the Gazebo bridge may not be running. Re-run Terminal 3.
- Check `ros2 topic list` for `/livox/lidar`

### Cones detected in wrong positions (or none detected)

1. Verify `lidar_yaw_offset_deg = -90.0` in `params.yaml`
2. In RViz, display `/livox/lidar` raw PointCloud2 in frame `base_link`.
   Cones directly ahead should appear at positive X (forward).
   If they appear to the right (+Y), the rotation correction is wrong.
3. Check `lidar_height`: if too high, ground plane bleeds into cone band.
   Measure the actual mount height and update the parameter.

### Vehicle oscillates (S-curves down the lane)

- **Reduce `look_ahead_dist`** from 3.0 → 2.0 m — you're reacting too late
- **Reduce `max_speed`** — oscillation often disappears at lower speed
- **Check `wheel_base`** — if too large/small, Pure Pursuit misjudges steering

### Vehicle cuts corners (misses tight turns)

- **Increase `look_ahead_dist`** — 3.0 → 4.0 m so it sees the turn earlier
- **Reduce `max_speed`** on tight sections

### "No cones" stop triggers mid-course

- Increase `no_cone_stop_sec` (e.g., 3.0 s) for more tolerance
- Check `cluster_min_pts`: reduce to 3 if far cones have sparse coverage
- Verify `cone_detect_range` is large enough

### PX4 exits offboard mode mid-run

Offboard mode requires continuous setpoints at ≥ 2 Hz. If the node crashes
or hangs, PX4 exits offboard after 0.5 s. The node publishes at 20 Hz so this
should not happen in normal operation. If it does:
- Check CPU usage — if `cone_detector.py` is too slow, reduce input cloud size
  by decreasing `cone_detect_range`
- Check for Python exceptions in the node terminal output

---

## File Quick Reference

| Need to… | Edit this file |
|----------|---------------|
| Tune detection / planning / speed | `src/cone_following/config/params.yaml` |
| Override params for simulation | `src/cone_following/config/sitl_params.yaml` |
| Change LiDAR mount offset (TF position) | `src/cone_following/launch/cone_following.launch.py` |
| Change the detection algorithm | `src/cone_following/cone_following/cone_detector.py` |
| Change path planning / stop logic | `src/cone_following/cone_following/path_planner.py` |
| Change PX4 arming / speed limits | `src/cone_following/cone_following/px4_interface.py` |
| Change the Gazebo course layout | `src/cone_following_sim/scripts/generate_course.py` |
| Change the rover model LiDAR specs | `src/cone_following_sim/models/rover_ackermann_lidar/model.sdf` |
