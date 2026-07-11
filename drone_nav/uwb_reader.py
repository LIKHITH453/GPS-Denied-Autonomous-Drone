import serial
import threading
import struct


class UWBReader:
    HEADER = b"CmdM:4"
    HEADER_LEN = 6

    POS_X_OFFSET = 11
    POS_Y_OFFSET = 15

    def __init__(self):
        self.ser = None
        self._connected = False
        self._position = (None, None)
        self.lock = threading.Lock()
        self.running = True
        self._buf = b""

    def connect(self, port="/dev/ttyACM0", baudrate=115200, timeout=1):
        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        self._connected = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        return True

    def _read_loop(self):
        while self.running and self._connected:
            try:
                chunk = self.ser.read(1024)
                if not chunk:
                    continue
                self._buf += chunk
                self._parse_buffer()
            except serial.SerialException:
                break
            except Exception:
                pass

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
                x_cm = struct.unpack_from("<i", data, self.POS_X_OFFSET)[0]
                y_cm = struct.unpack_from("<i", data, self.POS_Y_OFFSET)[0]
                if -500 < x_cm < 10500 and -500 < y_cm < 10500:
                    with self.lock:
                        self._position = (x_cm / 100.0, y_cm / 100.0)

            self._buf = self._buf[total:]

    def get_position(self):
        with self.lock:
            return self._position

    def stop(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self._connected = False
