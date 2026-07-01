# Square Mission — PX4 SITL + Gazebo Harmonic + ROS2 + MAVROS

Autonomous square-pattern flight demo on PX4 SITL, using MAVROS OFFBOARD
control. Includes takeoff scripts (PyMAVLink and MAVROS), a Gazebo camera
relay, and RViz configs for visualizing sensor data.

## Demo video

`media/SquareMission.webm` — recording of the square mission running end
to end in SITL. Clone the repo and open the file to view it (GitHub does
not preview `.webm` inline).

## Prerequisites (one-time)

Requires a working PX4-Autopilot checkout and ROS2 Humble.

```bash
# Build PX4 SITL
cd ~/Documents/PX4-Autopilot
make px4_sitl gz_x500_mono_cam

# Build px4_msgs ROS2 workspace
mkdir -p ~/ros2_px4_ws/src
bash Tools/copy_to_ros_ws.sh ~/ros2_px4_ws
cd ~/ros2_px4_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select px4_msgs
cd ~/Documents/PX4-Autopilot
```

Clone this repo somewhere convenient, e.g. `~/Documents/Sqaure_mission`.
The commands below assume that path — adjust if you cloned elsewhere.

---

## Launch sequence (5 terminals)

### Terminal 1 — PX4 SITL + Gazebo

Default world:
```bash
cd ~/Documents/PX4-Autopilot
make px4_sitl gz_x500_mono_cam
```

Baylands world (larger, takes ~60s to load):
```bash
cd ~/Documents/PX4-Autopilot
PX4_GZ_WORLD=baylands make px4_sitl gz_x500_mono_cam
```

Wait for: `INFO [px4] Startup script returned successfully`

### Terminal 2 — Micro XRCE-DDS bridge (PX4 → ROS2)

```bash
MicroXRCEAgent udp4 -p 8888
```

Wait for: `session established`

### Terminal 3 — MAVROS

```bash
source /opt/ros/humble/setup.bash
ros2 launch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580" gcs_url:="udp://@127.0.0.1:14550"
```

Check connection:
```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /mavros/state --once
# connected: true  mode: AUTO.LOITER
```

### Terminal 4 — RViz2

MAVROS visualization (IMU, Odometry, TF, FlightPath):
```bash
source /opt/ros/humble/setup.bash
rviz2 -d ~/Documents/Sqaure_mission/mavros_sensors.rviz
```

Sensor relay visualization (IMU, GPS path, camera):
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_px4_ws/install/setup.bash
python3 ~/Documents/Sqaure_mission/px4_relay_node.py &
python3 ~/Documents/Sqaure_mission/gz_camera_relay.py &
rviz2 -d ~/Documents/Sqaure_mission/px4_sensors.rviz
```

### Terminal 5 — Mission

Square mission (OFFBOARD via MAVROS):
```bash
source /opt/ros/humble/setup.bash

# Default: 7m altitude, 5x5m square
python3 ~/Documents/Sqaure_mission/square_mission.py

# Custom altitude and square size
python3 ~/Documents/Sqaure_mission/square_mission.py --alt 20 --side 100

# All options
python3 ~/Documents/Sqaure_mission/square_mission.py \
  --alt 20      \  # takeoff altitude in metres
  --side 100    \  # square side length in metres
  --radius 2.0     # waypoint accept radius in metres (default 0.4)
```

Stop mid-flight:
```bash
source /opt/ros/humble/setup.bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'AUTO.LAND'}"
```

Other flight scripts included:
```bash
# Simple takeoff + hover via MAVROS, Ctrl+C -> RTL
python3 ~/Documents/Sqaure_mission/mavros_takeoff.py

# Simple takeoff + hover via PyMAVLink (no MAVROS needed), Ctrl+C -> RTL
python3 ~/Documents/Sqaure_mission/takeoff.py
```

---

## Key ports

| Service | Local port | Remote port |
|---------|-----------|-------------|
| DDS agent | 8888 UDP | — |
| MAVLink GCS | 18570 (PX4 listens) | 14550 (GCS listens) |
| MAVLink offboard | 14580 (PX4 listens) | 14540 (MAVROS listens) |
| PyMAVLink | `udpin:0.0.0.0:14550` | — |

## ROS2 topics

| Topic | Type | Source |
|-------|------|--------|
| `/mavros/state` | mavros_msgs/State | MAVROS |
| `/mavros/imu/data` | sensor_msgs/Imu | MAVROS |
| `/mavros/local_position/pose` | geometry_msgs/PoseStamped | MAVROS |
| `/mavros/local_position/odom` | nav_msgs/Odometry | MAVROS |
| `/mavros/global_position/raw/fix` | sensor_msgs/NavSatFix | MAVROS |
| `/fmu/out/sensor_combined` | px4_msgs/SensorCombined | DDS |
| `/fmu/out/vehicle_local_position_v1` | px4_msgs/VehicleLocalPosition | DDS |
| `/px4/imu` | sensor_msgs/Imu | relay node |
| `/px4/navsatfix` | sensor_msgs/NavSatFix | relay node |
| `/drone/camera/image_raw` | sensor_msgs/Image | gz_camera_relay.py |

---

## Files

```
├── takeoff.py            PyMAVLink takeoff (arm→TAKEOFF→LOITER→RTL)
├── mavros_takeoff.py     MAVROS ROS2 takeoff (arm→TAKEOFF→LOITER→RTL)
├── square_mission.py     MAVROS OFFBOARD square mission (--alt --side --radius)
├── px4_relay_node.py     px4_msgs → sensor_msgs relay
├── gz_camera_relay.py    Gazebo RGB cam → ROS2 Image (no ros_gz_bridge needed)
├── camera_bridge.sh      launches gz_camera_relay.py with env sourced
├── launch_sitl.sh        convenience launcher for PX4 SITL + Gazebo
├── mavros_sensors.rviz   RViz2 config for MAVROS topics
├── px4_sensors.rviz      RViz2 config for px4_msgs relay + camera
└── media/
    └── SquareMission.webm   demo recording
```

## Known quirks

- **Baylands world**: Takes ~60s to load. Needs `ATTEMPTS=120` patched in
  PX4's `ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim`.
- **MAVROS arm**: Requires GCS heartbeat. `mavros_takeoff.py` handles this
  internally via a pymavlink background thread.
- **COM_POWER_COUNT**: Must be 0 for SITL (no real power module). Both
  takeoff scripts set this automatically.
- **MAVROS timesync**: Time jumps occur with Gazebo sim time. Not fatal
  but causes log noise. Disable with `timesync_rate: 0.0` in config yaml.
- **px4_msgs QoS**: Must use `BEST_EFFORT + VOLATILE` (not RELIABLE) to
  match PX4 DDS publisher.
- **vehicle_local_position**: Topic is versioned —
  `/fmu/out/vehicle_local_position_v1`, not `vehicle_local_position`.
