import time
import math
import config


class MissionManager:
    def __init__(self, waypoints=None):
        if waypoints is None:
            self.waypoints = [
                {"x": wp[0], "y": wp[1], "z": wp[2], "yaw": config.WAYPOINT_YAW}
                for wp in config.WAYPOINTS
            ]
        else:
            self.waypoints = waypoints
        self.current_index = 0
        self.mission_complete = False
        self._pause_requested = False
        self._abort_requested = False

    def get_current_target(self):
        if self.mission_complete or self.current_index >= len(self.waypoints):
            return None
        return self.waypoints[self.current_index]

    def is_at_target(self, x, y, z, tolerance=None):
        if tolerance is None:
            tolerance = config.WAYPOINT_RADIUS
        target = self.get_current_target()
        if target is None:
            return False
        dx = x - target["x"]
        dy = y - target["y"]
        dz = z - target["z"]
        dist = math.sqrt(dx**2 + dy**2 + dz**2)
        return dist < tolerance

    def advance(self):
        if self.current_index < len(self.waypoints) - 1:
            self.current_index += 1
            return True
        self.mission_complete = True
        return False

    def pause(self):
        self._pause_requested = True

    def resume(self):
        self._pause_requested = False

    def abort(self):
        self._abort_requested = True
        self.mission_complete = True

    def is_paused(self):
        return self._pause_requested

    def is_aborted(self):
        return self._abort_requested

    def reset(self):
        self.current_index = 0
        self.mission_complete = False
        self._pause_requested = False
        self._abort_requested = False

    def set_waypoints(self, waypoints):
        self.waypoints = waypoints
        self.reset()
