import serial
import threading
import struct
import time
import logging

logger = logging.getLogger(__name__)


class UWBReader:
    HEADER = b"CmdM:4"
    HEADER_LEN = 6

    POS_X_OFFSET = 11
    POS_Y_OFFSET = 15
    MASK_OFFSET = 9

    def __init__(self, jump_threshold=5.0):
        self.ser = None
        self._connected = False
        self._position = (None, None)
        self._last_valid_position = None
        self._anchor_count = 0
        self._last_valid_time = 0.0
        self.jump_threshold = jump_threshold
        self.lock = threading.Lock()
        self.running = True
        self._buf = b""

    @property
    def last_uwb_time(self):
        return self._last_valid_time

    def connect(self, port="/dev/ttyACM0", baudrate=115200, timeout=1):
        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        self._connected = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        logger.info("UWB connected on %s at %d baud", port, baudrate)
        return True

    def _read_loop(self):
        while self.running and self._connected:
            try:
                chunk = self.ser.read(1024)
                if not chunk:
                    continue
                self._buf += chunk
                self._parse_buffer()
            except serial.SerialException as e:
                logger.error("UWB serial error: %s", e)
                break
            except Exception as e:
                logger.warning("UWB read loop error: %s", e)

    def _check_jump(self, new_x, new_y):
        if self._last_valid_position is None:
            return True
        dx = new_x - self._last_valid_position[0]
        dy = new_y - self._last_valid_position[1]
        dist = (dx * dx + dy * dy) ** 0.5
        if dist > self.jump_threshold:
            logger.warning(
                "UWB position jump %.1fm > %.1fm threshold, rejecting",
                dist,
                self.jump_threshold,
            )
            return False
        return True

    def _parse_buffer(self):
        while True:
            idx = self._buf.find(self.HEADER)
            if idx < 0:
                if len(self._buf) > 64:
                    self._buf = b""
                return

            if idx > 0:
                self._buf = self._buf[idx:]

            if len(self._buf) < 7:
                return

            pkt_len = self._buf[6]
            total = 7 + pkt_len + 2
            if len(self._buf) < total:
                return

            data = self._buf[7 : 7 + pkt_len]

            if pkt_len >= 19:
                mask = data[self.MASK_OFFSET] if len(data) > self.MASK_OFFSET else 0
                anchor_count = bin(mask).count("1")
                x_cm = struct.unpack_from("<i", data, self.POS_X_OFFSET)[0]
                y_cm = struct.unpack_from("<i", data, self.POS_Y_OFFSET)[0]

                if -500 < x_cm < 10500 and -500 < y_cm < 10500:
                    new_x = x_cm / 100.0
                    new_y = y_cm / 100.0
                    if self._check_jump(new_x, new_y):
                        with self.lock:
                            self._position = (new_x, new_y)
                            self._last_valid_position = (new_x, new_y)
                            self._anchor_count = anchor_count
                        self._last_valid_time = time.time()

            self._buf = self._buf[total:]

    def get_position(self):
        with self.lock:
            return self._position

    def anchor_count(self):
        with self.lock:
            return self._anchor_count

    def stop(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception as e:
                logger.warning("UWB stop error: %s", e)
        self._connected = False
