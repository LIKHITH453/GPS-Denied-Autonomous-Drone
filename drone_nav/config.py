import os
import math

# ── Sensor Ports ──
LIDAR_PORT = "/dev/ttyUSB0"
LIDAR_BAUDRATE = 460800

UWB_PORT = "/dev/ttyACM0"
UWB_BAUDRATE = 115200

PIXHAWK_PORT = "/dev/ttyAMA0"
PIXHAWK_BAUDRATE = 921600

# ── UWB Anchor Positions (field corners) ──
ANCHORS = [
    {"id": 0, "x": 0.0, "y": 0.0},
    {"id": 1, "x": 100.0, "y": 0.0},
    {"id": 2, "x": 0.0, "y": 100.0},
    {"id": 3, "x": 100.0, "y": 100.0},
]

# ── Geofence (no-fly zone = outside anchor rectangle) ──
GEOFENCE = {
    "x_min": -2.0,
    "x_max": 102.0,
    "y_min": -2.0,
    "y_max": 102.0,
    "z_max": 30.0,
}

# ── Waypoints (x, y, z, yaw) ──
WAYPOINTS = [
    {"x": 10.0, "y": 10.0, "z": 5.0, "yaw": 0.0},
    {"x": 30.0, "y": 20.0, "z": 5.0, "yaw": 90.0},
    {"x": 50.0, "y": 50.0, "z": 5.0, "yaw": 180.0},
    {"x": 70.0, "y": 80.0, "z": 5.0, "yaw": 270.0},
    {"x": 90.0, "y": 90.0, "z": 5.0, "yaw": 0.0},
]

# ── Control Tuning ──
ALTITUDE = 5.0
WAYPOINT_RADIUS = 2.0
YAW_RATE = 30.0
XY_GAIN = 1.0
Z_GAIN = 1.0
YAW_GAIN = 2.0

# ── Battery ──
BATTERY_LOW = 30.0
BATTERY_CRITICAL = 15.0

# ── EKF Parameters ──
EKF_DT = 0.02
EKF_POS_STD = 0.3
EKF_VEL_STD = 0.1

# ── LiDAR Grid ──
GRID_RESOLUTION = 0.5
OBSTACLE_THRESHOLD = 0.3
OCCUPANCY_TIMEOUT = 2.0
