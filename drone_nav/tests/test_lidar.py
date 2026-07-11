from rplidar import RPLidar
class ScanMeasurement:
    def __init__(self, angle, distance, quality=0):
        self.angle = angle
        self.distance = distance
        self.quality = quality
class RPLidarC1:
    def __init__(self):
        self.lidar = None
        self._connected = False
    def connect(self, port="/dev/ttyUSB0", baudrate=460800, timeout=3):
        self.lidar = RPLidar(port, baudrate=baudrate, timeout=timeout)
        self.lidar.start_motor()
        self._connected = True
    def force_scan(self):
        if not self._connected:
            return iter([])
        for scan in self.lidar.iter_scans(min_dist=10):
            for (quality, angle, distance) in scan:
                yield ScanMeasurement(
                    angle=angle,
                    distance=distance * 1000,
                    quality=quality,
                )
    def start_motor(self):
        if self._connected:
            self.lidar.start_motor()
    def stop_motor(self):
        if self._connected:
            self.lidar.stop_motor()
    def stop(self):
        try:
            if self._connected:
                self.lidar.stop()
        except Exception:
            pass
    def disconnect(self):
        try:
            if self._connected:
                self.lidar.stop_motor()
                self.lidar.disconnect()
        except Exception:
            pass
        self._connected = False
