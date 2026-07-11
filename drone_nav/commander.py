import time
import math
import numpy as np
from config import (
    ALTITUDE,
    XY_GAIN,
    Z_GAIN,
    YAW_GAIN,
    YAW_RATE,
    BATTERY_LOW,
    BATTERY_CRITICAL,
)


class Commander:
    def __init__(self, mavlink_conn):
        self.conn = mavlink_conn
        self.armed = False
        self.mode = "STABILIZE"
        self._target_altitude = ALTITUDE

    def arm(self):
        self.conn.arducopter_arm()
        self.conn.motors_armed_wait()
        self.armed = True

    def disarm(self):
        self.conn.arducopter_disarm()
        self.armed = False

    def takeoff(self, target_altitude=None):
        if target_altitude is None:
            target_altitude = ALTITUDE
        self._target_altitude = target_altitude
        self.conn.mav.command_long_send(
            self.conn.target_system,
            self.conn.target_component,
            22,
            0,
            0,
            0,
            0,
            target_altitude,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def land(self):
        self.conn.mav.command_long_send(
            self.conn.target_system,
            self.conn.target_component,
            21,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def set_mode(self, mode):
        if mode == "GUIDED":
            self.conn.set_mode_guided()
        elif mode == "STABILIZE":
            self.conn.set_mode_stabilize()
        elif mode == "LAND":
            self.conn.set_mode_land()
        elif mode == "LOITER":
            self.conn.set_mode_loiter()
        self.mode = mode

    def send_position_target(self, x, y, z, yaw=None):
        yaw_deg = yaw if yaw is not None else 0.0
        yaw_rad = math.radians(yaw_deg)
        self.conn.mav.set_position_target_local_ned_send(
            0,
            self.conn.target_system,
            self.conn.target_component,
            9,
            0b0000111111111000,
            x,
            y,
            -z,
            0,
            0,
            0,
            0,
            0,
            0,
            yaw_rad,
            0,
        )

    def compute_velocity(self, current, target, gain=None):
        if gain is None:
            gain = XY_GAIN
        error = target - current
        velocity = error * gain
        velocity = np.clip(velocity, -2.0, 2.0)
        return velocity

    def send_velocity(self, vx, vy, vz, yaw_rate=0):
        self.conn.mav.set_position_target_local_ned_send(
            0,
            self.conn.target_system,
            self.conn.target_component,
            9,
            0b0000111111000111,
            0,
            0,
            0,
            vx,
            vy,
            vz,
            0,
            0,
            0,
            0,
            yaw_rate,
        )

    def send_attitude_target(self, roll, pitch, yaw, thrust):
        self.conn.mav.set_attitude_target_send(
            0,
            self.conn.target_system,
            self.conn.target_component,
            0,
            0,
            roll,
            pitch,
            yaw,
            [thrust, 0, 0, 0],
        )

    def check_battery(self, voltage):
        if voltage < BATTERY_CRITICAL:
            return "CRITICAL"
        if voltage < BATTERY_LOW:
            return "LOW"
        return "OK"
