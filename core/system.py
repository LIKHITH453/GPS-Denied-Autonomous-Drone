import time
import math
import threading
import logging
import numpy as np
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

import config
from navigation.ekf import EKF
from drivers.gps import GPSConverter
from navigation.planner import OccupancyGrid, DStarLite
from navigation.mission import MissionManager
from drivers.commander import Commander
from drivers.lidar import RPLidarC1
from drivers.uwb import UWBReader, set_anchor_positions
from interface.web_server import WebServer
from core.state import SensorState, FailsafeLevel
from core.fail_safe import FailSafe
from core.pid import PID
from core.pure_pursuit import PurePursuit

logger = logging.getLogger(__name__)


class DroneSystem:
    def __init__(self):
        self.running = True
        self.sensors = SensorState()
        self.fail_safe = FailSafe(config)
        self.pursuit = PurePursuit()
        self.pid_x = PID(
            config.PID_XY_KP,
            config.PID_XY_KI,
            config.PID_XY_KD,
            config.PID_INT_MAX,
            config.PID_OUT_MAX,
        )
        self.pid_y = PID(
            config.PID_XY_KP,
            config.PID_XY_KI,
            config.PID_XY_KD,
            config.PID_INT_MAX,
            config.PID_OUT_MAX,
        )
        self.pid_z = PID(
            config.PID_Z_KP,
            config.PID_Z_KI,
            config.PID_Z_KD,
            config.PID_INT_MAX,
            config.PID_OUT_MAX,
        )

        self.ekf = EKF()
        self.gps_conv = GPSConverter()
        self.occ_grid = OccupancyGrid()
        self.planner = DStarLite(self.occ_grid)
        self.mission = MissionManager()
        self.conn = None
        self.commander = None
        self.lidar = RPLidarC1()
        self.uwb = None
        self.web = WebServer(self)

        self._last_time = time.time()
        self._ekf_cov_trace = None
        self._last_web_push = 0.0

    def _set_param(self, name, value, retries=1):
        for attempt in range(retries):
            try:
                self.conn.mav.param_set_send(
                    self.conn.target_system,
                    self.conn.target_component,
                    name.encode(),
                    float(value),
                    mavlink.MAV_PARAM_TYPE_REAL32,
                )
                ack = self.conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
                if ack and ack.param_id.rstrip("\x00") == name:
                    logger.info("param %s = %.1f", name, ack.param_value)
                    return True
            except Exception as e:
                logger.warning("param %s attempt %d failed: %s", name, attempt, e)
        logger.warning("failed to set param %s after %d retries", name, retries)
        return False

    def setup_pixhawk(self):
        try:
            self.conn = mavutil.mavlink_connection(
                config.PIXHAWK_PORT, baud=config.PIXHAWK_BAUD
            )
            self.conn.wait_heartbeat(timeout=5)
            self.commander = Commander(self.conn)
            self.sensors.connected = True
            self.sensors.last_heartbeat_time = time.time()
            logger.info(
                "Pixhawk connected on %s at %d baud",
                config.PIXHAWK_PORT,
                config.PIXHAWK_BAUD,
            )
            logger.info("Pixhawk parameters set via Mission Planner, skipping push")
        except Exception as e:
            logger.error("Pixhawk connection failed: %s", e)

    def setup_lidar(self):
        try:
            self.lidar.connect(config.LIDAR_PORT, config.LIDAR_BAUD)
            self.sensors.last_lidar_time = time.time()
            logger.info(
                "LiDAR connected on %s at %d baud", config.LIDAR_PORT, config.LIDAR_BAUD
            )
        except Exception as e:
            logger.error("LiDAR connection failed: %s", e)

    def setup_uwb(self):
        try:
            from drivers.uwb import set_fixed_tag_z

            set_anchor_positions(config.ANCHOR_POSITIONS)
            if config.UWB_FIXED_Z is not None:
                set_fixed_tag_z(config.UWB_FIXED_Z)
            gf = config.GEOFENCE
            bounds = (gf["x_min"], gf["x_max"], gf["y_min"], gf["y_max"])
            self.uwb = UWBReader(
                jump_threshold=config.POSITION_JUMP_THRESHOLD,
                position_bounds=bounds,
            )
            self.uwb.connect(config.UWB_PORT, config.UWB_BAUD)
            self.sensors.last_uwb_time = time.time()
            logger.info(
                "UWB connected on %s at %d baud", config.UWB_PORT, config.UWB_BAUD
            )
        except Exception as e:
            logger.error("UWB connection failed: %s", e)

    def lidar_thread(self):
        if not self.lidar._connected:
            return
        last_web_update = 0
        pts = []
        try:
            for scan in self.lidar.start_scan():
                if not self.running:
                    break
                if scan.distance > 0 and scan.distance < 12000:
                    dist_m = scan.distance / 1000.0
                    rad = np.radians(scan.angle)
                    ox = dist_m * np.cos(rad)
                    oy = dist_m * np.sin(rad)
                    self.occ_grid.update(ox, oy, dist_m < 0.5)
                    pts.append({"angle": scan.angle, "distance": dist_m})
                    now = time.time()
                    if now - last_web_update > 0.5:
                        self.web.state["lidar"] = pts[-360:]
                        self.web.push_state()
                        last_web_update = now
        except Exception as e:
            logger.error("LiDAR thread error: %s", e)

    def mavlink_thread(self):
        if not self.sensors.connected:
            return
        while self.running:
            try:
                msg = self.conn.recv_match(blocking=False)
                if msg:
                    self._handle_mavlink(msg)
            except Exception as e:
                logger.warning("MAVLink recv error: %s", e)
            time.sleep(0.001)

    def _handle_mavlink(self, msg):
        mtype = msg.get_type()
        try:
            if mtype == "HEARTBEAT":
                mode_fn = getattr(mavlink, "mavlink_mode_string", None)
                if mode_fn:
                    try:
                        mode = mode_fn(msg.custom_mode)
                        if mode:
                            self.sensors.flight_mode = mode
                    except Exception:
                        pass
                else:
                    MODE_MAP = {
                        0: "STABILIZE",
                        1: "ACRO",
                        2: "ALT_HOLD",
                        3: "AUTO",
                        4: "GUIDED",
                        5: "LOITER",
                        6: "RTL",
                        7: "CIRCLE",
                        9: "LAND",
                        16: "POSHOLD",
                        17: "BRAKE",
                    }
                    self.sensors.flight_mode = MODE_MAP.get(
                        msg.custom_mode & 0xFF, "UNKNOWN"
                    )
                self.sensors.last_heartbeat_time = time.time()
                armed = msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                self.sensors.armed = bool(armed)

            elif mtype == "ATTITUDE":
                self.sensors.yaw = msg.yaw * 180.0 / np.pi

            elif mtype == "LOCAL_POSITION_NED":
                self.sensors.velocity = (msg.vx, msg.vy, msg.vz)
                self.ekf.update_velocity(msg.vx, msg.vy, msg.vz)

            elif mtype == "GLOBAL_POSITION_INT":
                self.web.state["gps"] = {
                    "lat": msg.lat / 1e7,
                    "lon": msg.lon / 1e7,
                    "alt": msg.relative_alt / 1000.0,
                }

            elif mtype == "SYS_STATUS":
                voltage = msg.voltage_battery / 1000.0
                remaining = msg.battery_remaining
                self.sensors.battery_voltage = voltage
                self.sensors.battery_pct = remaining
                self.web.state["battery"] = {
                    "voltage": voltage,
                    "current": msg.current_battery / 100.0,
                    "remaining": remaining,
                }

            elif mtype == "OPTICAL_FLOW":
                self.sensors.optical_flow_quality = msg.quality
                self.sensors.ground_distance = msg.ground_distance
                self.web.state["optical_flow_quality"] = msg.quality

            elif mtype == "DISTANCE_SENSOR":
                self.sensors.ground_distance = msg.current_distance / 100.0

        except Exception as e:
            logger.warning("Error handling MAVLink %s: %s", mtype, e)

    def uwb_update_thread(self):
        if self.uwb is None:
            return
        while self.running:
            try:
                x, y, z = self.uwb.get_position()
                if x is not None and y is not None:
                    self.sensors.last_uwb_time = time.time()
                    self.ekf.update_position(x, y, z)
                    self.sensors.position = (x, y, z)
                    self.web.state["uwb"] = {"x": x, "y": y, "z": z}
                    if self.conn:
                        self.conn.mav.vision_position_estimate_send(
                            int(time.time() * 1e6),
                            x,
                            y,
                            z if z else 0,
                            0,
                            0,
                            0,
                        )
                now = time.time()
                if now - self._last_web_push > 0.05:
                    self.web.push_state()
                    self._last_web_push = now
            except Exception as e:
                logger.warning("UWB update error: %s", e)
            time.sleep(1.0 / config.CONTROL_RATE_HZ)

    def control_loop(self):
        if not self.sensors.connected or not self.commander:
            logger.error("Cannot start control loop: Pixhawk not connected")
            return
        while self.running:
            try:
                now = time.time()
                dt = now - self._last_time
                self._last_time = now
                if dt > 0.1:
                    dt = 1.0 / config.CONTROL_RATE_HZ

                state = self.ekf.get_state()
                self.sensors.position = (
                    state.get("x", 0.0),
                    state.get("y", 0.0),
                    state.get("z", 0.0),
                )

                self.fail_safe.update(self.sensors)
                fs_level = self.sensors.failsafe_level

                rtl_requested = self.fail_safe.return_to_launch
                is_manual = self.fail_safe.is_manual(self.sensors)

                self._ekf_cov_trace = (
                    np.trace(self.ekf.P) if hasattr(self.ekf, "P") else None
                )

                if is_manual:
                    self.mission.pause()
                    self.pid_x.reset_all()
                    self.pid_y.reset_all()
                    self.pid_z.reset_all()
                    time.sleep(1.0 / config.CONTROL_RATE_HZ)
                    continue

                if fs_level == FailsafeLevel.CRITICAL:
                    logger.critical("Failsafe CRITICAL — landing")
                    try:
                        self.commander.land()
                    except Exception as e:
                        logger.error("Land command failed: %s", e)
                    self.web.state["failsafe_level"] = "CRITICAL"
                    self.web.push_state()
                    time.sleep(1.0 / config.CONTROL_RATE_HZ)
                    continue

                if fs_level == FailsafeLevel.CAUTION:
                    logger.warning(
                        "Failsafe CAUTION — loitering%s",
                        ", RTL requested" if rtl_requested else "",
                    )
                    self.mission.pause()
                    if rtl_requested:
                        self.commander.set_mode("RTL")
                    else:
                        self.commander.send_velocity(0, 0, 0, 0)
                    self.web.state["failsafe_level"] = "CAUTION"
                    self.web.push_state()
                    time.sleep(1.0 / config.CONTROL_RATE_HZ)
                    continue

                if fs_level == FailsafeLevel.DEGRADED:
                    self.pid_x.out_max = config.PID_OUT_MAX * 0.5
                    self.pid_y.out_max = config.PID_OUT_MAX * 0.5
                    self.pid_z.out_max = config.PID_OUT_MAX * 0.5
                else:
                    self.pid_x.out_max = config.PID_OUT_MAX
                    self.pid_y.out_max = config.PID_OUT_MAX
                    self.pid_z.out_max = config.PID_OUT_MAX

                target = self.mission.get_current_target()
                if target and not self.mission.is_paused():
                    tx, ty, tz = target["x"], target["y"], target["z"]

                    heading_rad = math.radians(self.sensors.yaw)

                    path = (
                        self.planner.plan((state["x"], state["y"]), (tx, ty))
                        if self.lidar._connected
                        else [(tx, ty)]
                    )

                    vx, vy, yaw_rate, idx = self.pursuit.compute(
                        state["x"],
                        state["y"],
                        heading_rad,
                        path,
                    )

                    vx_trim = self.pid_x.compute(tx - state["x"], dt)
                    vy_trim = self.pid_y.compute(ty - state["y"], dt)
                    vz_trim = self.pid_z.compute(tz - state["z"], dt)

                    self.commander.send_velocity(
                        vx + vx_trim, vy + vy_trim, vz_trim, yaw_rate
                    )

                    self.web.state["target"] = {"x": tx, "y": ty, "z": tz}
                    self.web.state["failsafe_level"] = fs_level
                    self.web.state["pid"] = {
                        "vx": vx + vx_trim,
                        "vy": vy + vy_trim,
                        "vz": vz_trim,
                        "yaw_rate": yaw_rate,
                        "vx_trim": vx_trim,
                        "vy_trim": vy_trim,
                        "vz_trim": vz_trim,
                        "distance": math.sqrt(
                            (tx - state["x"]) ** 2
                            + (ty - state["y"]) ** 2
                            + (tz - state["z"]) ** 2
                        ),
                    }
                    self.web.push_state()

                    if self.mission.is_at_target(state["x"], state["y"], state["z"]):
                        logger.info("Waypoint %d reached", self.mission.current_index)
                        self.mission.advance()
                        self.pid_x.reset_all()
                        self.pid_y.reset_all()
                        self.pid_z.reset_all()
                else:
                    self.commander.send_velocity(0, 0, 0, 0)

            except Exception as e:
                logger.error("Control loop error: %s", e)

            time.sleep(1.0 / config.CONTROL_RATE_HZ)

    def _startup_sequence(self):
        if not self.sensors.connected or not self.commander:
            logger.error("Cannot start: Pixhawk not connected")
            return False
        try:
            logger.info("Setting GUIDED mode...")
            self.commander.set_mode("GUIDED")
            time.sleep(1)
            logger.info("Arming...")
            self.commander.arm()
            time.sleep(1)
            alt = config.DEFAULT_TAKEOFF_ALT
            logger.info("Taking off to %.1fm...", alt)
            self.commander.takeoff(alt)
            for _ in range(30):
                time.sleep(0.5)
                z = self.ekf.get_state().get("z", 0)
                logger.info("Altitude: %.2fm", -z)
                if -z >= alt * 0.8:
                    logger.info("Takeoff complete at %.2fm", -z)
                    return True
            logger.warning("Takeoff timeout, continuing anyway")
            return True
        except Exception as e:
            logger.error("Startup sequence failed: %s", e)
            return False

    def start(self):
        logger.info("Starting DroneSystem...")
        self.web.start()
        self.setup_pixhawk()
        self.setup_lidar()
        self.setup_uwb()

        threads = []
        if self.lidar._connected:
            t = threading.Thread(target=self.lidar_thread, daemon=True)
            t.start()
            threads.append(t)
        if self.sensors.connected:
            t = threading.Thread(target=self.mavlink_thread, daemon=True)
            t.start()
            threads.append(t)
        if self.uwb is not None:
            t = threading.Thread(target=self.uwb_update_thread, daemon=True)
            t.start()
            threads.append(t)

        if self.sensors.connected:
            self._startup_sequence()
        self.control_loop()

    def stop(self):
        logger.info("Stopping DroneSystem...")
        self.running = False
        self.web.stop()
        if self.lidar._connected:
            self.lidar.stop()
            self.lidar.disconnect()
        if self.uwb is not None:
            self.uwb.stop()
        logger.info("System stopped")

    def get_status(self):
        return {
            "connected": self.sensors.connected,
            "lidar": self.lidar._connected,
            "uwb": self.uwb is not None and self.uwb._connected,
            "optical_flow_quality": self.sensors.optical_flow_quality,
            "flight_mode": self.sensors.flight_mode,
            "yaw": self.sensors.yaw,
            "armed": self.sensors.armed,
            "failsafe_level": self.sensors.failsafe_level,
            "battery_pct": self.sensors.battery_pct,
            "battery_voltage": self.sensors.battery_voltage,
            "mission": {
                "current_index": self.mission.current_index,
                "total": len(self.mission.waypoints),
                "complete": self.mission.mission_complete,
                "paused": self.mission.is_paused(),
            },
        }
