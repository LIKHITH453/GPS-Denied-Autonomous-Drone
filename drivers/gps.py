import numpy as np
from geographiclib.geodesic import Geodesic


class GPSConverter:
    def __init__(self):
        self._origin_set = False
        self._origin_lat = None
        self._origin_lon = None
        self._origin_alt = None

    def set_origin(self, lat, lon, alt=0.0):
        self._origin_lat = lat
        self._origin_lon = lon
        self._origin_alt = alt
        self._origin_set = True

    def gps_to_local(self, lat, lon, alt=0.0):
        if not self._origin_set:
            raise RuntimeError("origin not set")
        g = Geodesic.WGS84
        d = g.Inverse(self._origin_lat, self._origin_lon, lat, lon)
        x = d["s12"] * np.sin(np.radians(d["azi1"]))
        y = d["s12"] * np.cos(np.radians(d["azi1"]))
        z = alt - self._origin_alt if alt else 0.0
        return x, y, z

    def local_to_gps(self, x, y, z=0.0):
        if not self._origin_set:
            raise RuntimeError("origin not set")
        distance = np.sqrt(x**2 + y**2)
        azimuth = np.degrees(np.arctan2(x, y))
        g = Geodesic.WGS84
        d = g.Direct(self._origin_lat, self._origin_lon, azimuth, distance)
        return d["lat2"], d["lon2"], self._origin_alt + z

    def waypoints_from_gps(self, gps_waypoints):
        local_wps = []
        for wp in gps_waypoints:
            x, y, z = self.gps_to_local(wp["lat"], wp["lon"], wp.get("alt", 0.0))
            local_wps.append(
                {
                    "x": x,
                    "y": y,
                    "z": z,
                    "yaw": wp.get("yaw", 0.0),
                }
            )
        return local_wps
