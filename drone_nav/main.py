import sys
import time
import threading
import signal
import numpy as np
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from config import (
    PIXHAWK_PORT,
    PIXHAWK_BAUDRATE,
    LIDAR_PORT,
    LIDAR_BAUDRATE,
    UWB_PORT,
    UWB_BAUDRATE,
)

from ekf import EKF
from gps_converter import GPSConverter
from path_planner import OccupancyGrid, DStarLite
from mission_manager import MissionManager
from commander import Commander
from lidar_reader import RPLidarC1
from uwb_reader import UWBReader
from web_server import WebServer


class DroneSystem:
    def __init__(self):
        self.running = True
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
        self._flight_mode = "STABILIZE"
        self._heading = 0.0
        self._opticalflow_ok = False

        self._pixhawk_ok = False
        self._lidar_ok = False
        self._uwb_ok = False

    def setup_pixhawk(self):
        try:
            self.conn = mavutil.mavlink_connection(PIXHAWK_PORT, baud=PIXHAWK_BAUDRATE)
            self.conn.wait_heartbeat(timeout=5)
            self.commander = Commander(self.conn)
            self._pixhawk_ok = True
            print("Pixhawk connected")
        except Exception as e:
            print("Pixhawk FAIL:", e)

    def setup_lidar(self):
        try:
            self.lidar.connect(LIDAR_PORT, LIDAR_BAUDRATE)
            self._lidar_ok = True
            print("LiDAR connected")
        except Exception as e:
            print("LiDAR FAIL:", e)

    def setup_uwb(self):
        try:
            self.uwb = UWBReader()
            self.uwb.connect(UWB_PORT, UWB_BAUDRATE)
            self._uwb_ok = True
            print("UWB connected")
        except Exception as e:
            print("UWB FAIL:", e)

    def lidar_thread(self):
        if not self._lidar_ok:
            return
        last_web_update = 0
        pts = []
        try:
            for scan in self.lidar.force_scan():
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
            print("LiDAR thread error:", e)

    def mavlink_thread(self):
        if not self._pixhawk_ok:
            return
        while self.running:
            try:
                msg = self.conn.recv_match(blocking=False)
                if msg:
                    self._handle_mavlink(msg)
            except Exception:
                pass
            time.sleep(0.001)

    def _handle_mavlink(self, msg):
        mtype = msg.get_type()
        if mtype == "HEARTBEAT":
            mode = mavlink.mavlink_mode_string(msg.custom_mode)
            if mode:
                self._flight_mode = mode
        elif mtype == "ATTITUDE":
            self._heading = msg.yaw * 180.0 / np.pi
        elif mtype == "LOCAL_POSITION_NED":
            self.ekf.update_velocity(msg.vx, msg.vy, msg.vz)
        elif mtype == "GLOBAL_POSITION_INT":
            lat = msg.lat / 1e7
            lon = msg.lon / 1e7
            if not self.gps_conv._origin_set:
                self.gps_conv.set_origin(lat, lon)
            x, y, z = self.gps_conv.gps_to_local(lat, lon, msg.relative_alt / 1000.0)
            self.ekf.update_position(x, y, z)
            self.web.state["gps"] = {
                "lat": lat,
                "lon": lon,
                "alt": msg.relative_alt / 1000.0,
            }
        elif mtype == "SYS_STATUS":
            self.web.state["battery"] = {
                "voltage": msg.voltage_battery / 1000.0,
                "current": msg.current_battery / 100.0,
                "remaining": msg.battery_remaining,
            }
            self.web.push_state()
        elif mtype == "OPTICAL_FLOW":
            self._opticalflow_ok = True

    def uwb_update_thread(self):
        if not self._uwb_ok:
            return
        while self.running:
            x, y = self.uwb.get_position()
            if x is not None and y is not None:
                z = self.ekf.get_state()["z"]
                self.ekf.update_position(x, y, z)
                self.web.state["uwb"] = {"x": x, "y": y}
                if self.conn:
                    self.conn.mav.vision_position_estimate_send(
                        int(time.time() * 1e6),
                        x,
                        y,
                        z,
                        0,
                        0,
                        0,
                    )
            self.web.push_state()
            time.sleep(0.02)

    def control_loop(self):
        if not self._pixhawk_ok or not self.commander:
            return
        while self.running:
            target = self.mission.get_current_target()
            if target and not self.mission.is_paused():
                state = self.ekf.get_state()
                dx = target["x"] - state["x"]
                dy = target["y"] - state["y"]
                dz = target["z"] - state["z"]
                vx = self.commander.compute_velocity(state["x"], target["x"])
                vy = self.commander.compute_velocity(state["y"], target["y"])
                vz = self.commander.compute_velocity(state["z"], target["z"])
                self.commander.send_velocity(vx, vy, vz)
                self.web.state["target"] = target
                self.web.state["position"] = {
                    "x": state["x"],
                    "y": state["y"],
                    "z": state["z"],
                }
                self.web.push_state()
                if self.mission.is_at_target(state["x"], state["y"], state["z"]):
                    print(f"Waypoint {self.mission.current_index} reached")
                    self.mission.advance()
            time.sleep(0.02)

    def start(self):
        self.setup_pixhawk()
        self.setup_lidar()
        self.setup_uwb()

        threads = []
        if self._lidar_ok:
            t = threading.Thread(target=self.lidar_thread, daemon=True)
            t.start()
            threads.append(t)
        if self._pixhawk_ok:
            t = threading.Thread(target=self.mavlink_thread, daemon=True)
            t.start()
            threads.append(t)
        if self._uwb_ok:
            t = threading.Thread(target=self.uwb_update_thread, daemon=True)
            t.start()
            threads.append(t)

        self.web.start()
        self.control_loop()

    def stop(self):
        self.running = False
        self.web.stop()
        if self._lidar_ok:
            self.lidar.stop()
            self.lidar.disconnect()
        if self._uwb_ok:
            self.uwb.stop()
        print("System stopped")

    def get_status(self):
        return {
            "pixhawk": self._pixhawk_ok,
            "lidar": self._lidar_ok,
            "uwb": self._uwb_ok,
            "opticalflow": self._opticalflow_ok,
            "flight_mode": self._flight_mode,
            "heading": self._heading,
            "mission": {
                "current_index": self.mission.current_index,
                "total": len(self.mission.waypoints),
                "complete": self.mission.mission_complete,
            },
        }


def main():
    system = DroneSystem()

    def sigint_handler(sig, frame):
        print("\nShutting down...")
        system.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, sigint_handler)
    try:
        system.start()
    except Exception as e:
        print("Fatal:", e)
        system.stop()


if __name__ == "__main__":
    main()
