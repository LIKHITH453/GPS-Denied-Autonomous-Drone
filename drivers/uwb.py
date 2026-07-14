import serial
import threading
import struct
import time
import logging
import numpy as np

logger = logging.getLogger(__name__)

ANCHOR_POSITIONS = {}
FIXED_TAG_Z = None
SLOT_TO_ANCHOR = {0: 0, 1: 1, 2: 2, 3: 3, 4: 4, 5: 5, 6: 6, 7: 7}
PACKET_DATA_LEN = 91
HEADER = b"CmdM:4"
TOTAL_PACKET_LEN = 6 + 1 + PACKET_DATA_LEN + 1 + 2


def set_anchor_positions(positions: dict):
    global ANCHOR_POSITIONS
    ANCHOR_POSITIONS = positions


def set_fixed_tag_z(z):
    global FIXED_TAG_Z
    FIXED_TAG_Z = z


def set_slot_to_anchor(mapping: dict):
    global SLOT_TO_ANCHOR
    SLOT_TO_ANCHOR = mapping


def multilaterate(distances: dict) -> tuple:
    valid = {
        aid: d
        for aid, d in distances.items()
        if aid in ANCHOR_POSITIONS and d is not None and d > 0
    }
    if len(valid) < 3:
        return (None, None, None)

    if FIXED_TAG_Z is not None:
        adjusted = {}
        for aid, d in valid.items():
            az = ANCHOR_POSITIONS[aid][2]
            dz = FIXED_TAG_Z - az
            d2 = d * d - dz * dz
            if d2 < 0:
                continue
            adjusted[aid] = (
                d2**0.5,
                ANCHOR_POSITIONS[aid][0],
                ANCHOR_POSITIONS[aid][1],
            )
        if len(adjusted) < 3:
            return (None, None, None)
        ids = list(adjusted.keys())
        a0 = adjusted[ids[0]]
        A = []
        b = []
        for i in ids[1:]:
            ai = adjusted[i]
            A.append([2 * (ai[1] - a0[1]), 2 * (ai[2] - a0[2])])
            bi = (
                a0[0] ** 2
                - ai[0] ** 2
                - a0[1] ** 2
                + ai[1] ** 2
                - a0[2] ** 2
                + ai[2] ** 2
            )
            b.append(bi)
        A = np.array(A, dtype=float)
        b = np.array(b, dtype=float)
        try:
            if A.shape[0] < 2:
                return (None, None, None)
            x, residuals, rank, s = np.linalg.lstsq(A, b, rcond=None)
            return (float(x[0]), float(x[1]), FIXED_TAG_Z)
        except np.linalg.LinAlgError:
            return (None, None, None)

    ids = list(valid.keys())
    a0 = ANCHOR_POSITIONS[ids[0]]
    A = []
    b = []
    for i in ids[1:]:
        ai = ANCHOR_POSITIONS[i]
        A.append([2 * (ai[0] - a0[0]), 2 * (ai[1] - a0[1]), 2 * (ai[2] - a0[2])])
        bi = (
            valid[ids[0]] ** 2
            - valid[i] ** 2
            - a0[0] ** 2
            + ai[0] ** 2
            - a0[1] ** 2
            + ai[1] ** 2
            - a0[2] ** 2
            + ai[2] ** 2
        )
        b.append(bi)
    A = np.array(A, dtype=float)
    b = np.array(b, dtype=float)
    try:
        x, residuals, rank, s = np.linalg.lstsq(A, b, rcond=None)
        return (float(x[0]), float(x[1]), float(x[2]))
    except np.linalg.LinAlgError:
        return (None, None, None)


class UWBReader:
    def __init__(self, jump_threshold=5.0, ema_alpha=0.3, position_bounds=None):
        self.ser = None
        self._connected = False
        self._position = (None, None, None)
        self._last_valid_position = None
        self._smoothed_position = None
        self._anchor_distances = {}
        self._last_valid_time = 0.0
        self.jump_threshold = jump_threshold
        self.ema_alpha = ema_alpha
        self.position_bounds = position_bounds
        self.lock = threading.Lock()
        self.running = True
        self._buf = b""
        self._last_timer = 0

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
                chunk = self.ser.read(4096)
                if not chunk:
                    continue
                self._buf += chunk
                self._parse_buffer()
            except serial.SerialException as e:
                logger.error("UWB serial error: %s", e)
                break
            except Exception as e:
                logger.warning("UWB read loop error: %s", e)

    def _parse_buffer(self):
        while True:
            idx = self._buf.find(HEADER)
            if idx < 0:
                if len(self._buf) > 500:
                    self._buf = b""
                return
            if idx > 0:
                self._buf = self._buf[idx:]
            if len(self._buf) < TOTAL_PACKET_LEN:
                return
            if self._buf[6] != PACKET_DATA_LEN:
                self._buf = self._buf[1:]
                continue
            pkt = self._buf[:TOTAL_PACKET_LEN]
            xor_val = 0
            for b in pkt[6 : 7 + PACKET_DATA_LEN]:
                xor_val ^= b
            check_byte = pkt[7 + PACKET_DATA_LEN]
            foot = pkt[7 + PACKET_DATA_LEN + 1 : 7 + PACKET_DATA_LEN + 3]
            if xor_val != check_byte or foot != b"\r\n":
                self._buf = self._buf[1:]
                continue
            self._buf = self._buf[TOTAL_PACKET_LEN:]
            self._parse_packet(pkt)

    def _parse_packet(self, pkt):
        payload = pkt[7 : 7 + PACKET_DATA_LEN]
        timer = struct.unpack("<I", payload[0:4])[0]
        if timer == self._last_timer:
            return
        self._last_timer = timer

        slot_distances = {}
        for slot in range(8):
            offset = 43 + slot * 4
            d_mm = struct.unpack("<I", payload[offset : offset + 4])[0]
            if 100 < d_mm < 10000:
                slot_distances[slot] = d_mm / 1000.0

        if not slot_distances:
            return

        distances = {}
        for slot, d in slot_distances.items():
            aid = SLOT_TO_ANCHOR.get(slot, slot)
            if aid in ANCHOR_POSITIONS:
                distances[aid] = d

        self._anchor_distances = distances
        self._last_valid_time = time.time()

        x, y, z = multilaterate(distances)
        if x is not None:
            if self._in_bounds(x, y) and self._check_jump(x, y):
                if self._smoothed_position is None:
                    smoothed = (x, y)
                else:
                    sx, sy = self._smoothed_position
                    smoothed = (
                        self.ema_alpha * x + (1 - self.ema_alpha) * sx,
                        self.ema_alpha * y + (1 - self.ema_alpha) * sy,
                    )
                self._smoothed_position = smoothed
                with self.lock:
                    self._position = (*smoothed, z)
                    self._last_valid_position = smoothed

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

    def _in_bounds(self, x, y):
        if self.position_bounds is None:
            return True
        x_min, x_max, y_min, y_max = self.position_bounds
        ok = x_min <= x <= x_max and y_min <= y <= y_max
        if not ok:
            logger.warning("UWB position (%.2f, %.2f) outside bounds, rejecting", x, y)
        return ok

    def get_position(self):
        with self.lock:
            return self._position

    def get_distances(self):
        with self.lock:
            return dict(self._anchor_distances)

    def stop(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception as e:
                logger.warning("UWB stop error: %s", e)
        self._connected = False
