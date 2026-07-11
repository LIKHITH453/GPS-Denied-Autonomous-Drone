import time


class FailsafeLevel:
    NOMINAL = "NOMINAL"
    DEGRADED = "DEGRADED"
    CAUTION = "CAUTION"
    CRITICAL = "CRITICAL"
    MANUAL = "MANUAL"


class SensorState:
    def __init__(self):
        self.position = (0.0, 0.0, 0.0)
        self.velocity = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.altitude = 0.0
        self.ground_distance = 0.0
        self.battery_voltage = 0.0
        self.battery_pct = -1
        self.flight_mode = "UNKNOWN"
        self.armed = False
        self.connected = False
        self.failsafe_level = FailsafeLevel.NOMINAL
        self.optical_flow_quality = 0
        self.last_heartbeat_time = 0.0
        self.last_uwb_time = 0.0
        self.last_lidar_time = 0.0

    def to_dict(self):
        return {
            "position": list(self.position),
            "velocity": list(self.velocity),
            "yaw": self.yaw,
            "altitude": self.altitude,
            "ground_distance": self.ground_distance,
            "battery_voltage": self.battery_voltage,
            "battery_pct": self.battery_pct,
            "flight_mode": self.flight_mode,
            "armed": self.armed,
            "connected": self.connected,
            "failsafe_level": self.failsafe_level,
            "optical_flow_quality": self.optical_flow_quality,
        }
