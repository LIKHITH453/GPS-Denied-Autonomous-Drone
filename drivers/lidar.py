import serial
import struct
import time
import logging

logger = logging.getLogger(__name__)


class ScanMeasurement:
    def __init__(self, angle, distance, quality=0):
        self.angle = angle
        self.distance = distance
        self.quality = quality


class RPLidarC1:
    CMD_SYNC = b"\xa5"
    CMD_SCAN = b"\x20"
    CMD_STOP = b"\x25"
    CMD_RESET = b"\x40"
    CMD_MOTOR_PWM = b"\xf0"

    def __init__(self):
        self.ser = None
        self._connected = False
        self._last_scan_time = 0.0

    @property
    def last_scan_time(self):
        return self._last_scan_time

    def connect(self, port="/dev/ttyUSB0", baudrate=460800, timeout=3):
        self.ser = serial.Serial(
            port,
            baudrate,
            timeout=timeout,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
        )
        time.sleep(0.5)
        self._set_motor_pwm(660)
        self._connected = True
        logger.info("LiDAR connected on %s at %d baud", port, baudrate)

    def _send_cmd(self, cmd, payload=b""):
        if payload:
            size = struct.pack("B", len(payload))
            req = self.CMD_SYNC + cmd + size + payload
            checksum = 0
            for b in req:
                checksum ^= b
            req += struct.pack("B", checksum)
        else:
            req = self.CMD_SYNC + cmd
        self.ser.write(req)

    def _read_descriptor(self):
        raw = self.ser.read(7)
        if len(raw) != 7:
            return None
        if raw[:2] != b"\xa5\x5a":
            return None
        return raw

    def _set_motor_pwm(self, pwm):
        payload = struct.pack("<H", pwm)
        self._send_cmd(self.CMD_MOTOR_PWM, payload)

    def _stop_scan(self):
        try:
            self._send_cmd(self.CMD_STOP)
            time.sleep(0.05)
            self.ser.reset_input_buffer()
        except Exception as e:
            logger.warning("LiDAR stop error: %s", e)

    def start_scan(self):
        self._stop_scan()
        self._send_cmd(self.CMD_SCAN)
        desc = self._read_descriptor()
        if desc is None:
            logger.error("LiDAR scan descriptor missing")
            return

        while True:
            raw = self.ser.read(5)
            if len(raw) != 5:
                break

            b0, b1, b2, b3, b4 = raw

            s_bit = b0 & 1
            s_inv = (b0 >> 1) & 1
            if s_bit == s_inv:
                continue

            quality = b0 >> 2
            angle_raw = ((b1 >> 1) | (b2 << 7)) & 0x3FFF
            angle = angle_raw / 64.0
            distance_raw = b3 | (b4 << 8)
            distance = distance_raw / 4.0

            self._last_scan_time = time.time()

            if distance > 0 and angle == angle:
                yield ScanMeasurement(
                    angle=angle,
                    distance=distance,
                    quality=quality,
                )

    def start_motor(self):
        if self._connected:
            self._set_motor_pwm(660)

    def stop_motor(self):
        if self._connected:
            self._set_motor_pwm(0)

    def stop(self):
        try:
            self._stop_scan()
        except Exception as e:
            logger.warning("LiDAR stop error: %s", e)

    def disconnect(self):
        try:
            self._stop_scan()
            self._set_motor_pwm(0)
            if self.ser:
                self.ser.close()
        except Exception as e:
            logger.warning("LiDAR disconnect error: %s", e)
        self._connected = False
