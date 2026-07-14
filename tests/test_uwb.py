import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import time
from drivers.uwb import (
    UWBReader,
    set_anchor_positions,
    set_fixed_tag_z,
    set_slot_to_anchor,
)
from config import (
    UWB_PORT,
    UWB_BAUD as UWB_BAUDRATE,
    ANCHOR_POSITIONS,
    ANCHOR_IDS,
    UWB_FIXED_Z,
    GEOFENCE,
)


def test_uwb():
    set_anchor_positions(ANCHOR_POSITIONS)
    if UWB_FIXED_Z is not None:
        set_fixed_tag_z(UWB_FIXED_Z)
        print(f"2D mode: fixed tag Z = {UWB_FIXED_Z}m")
    bounds = (
        GEOFENCE["x_min"],
        GEOFENCE["x_max"],
        GEOFENCE["y_min"],
        GEOFENCE["y_max"],
    )
    uwb = UWBReader(position_bounds=bounds, ema_alpha=0.3)
    try:
        uwb.connect(UWB_PORT, UWB_BAUDRATE)
        print(f"UWB reader started on {UWB_PORT} @ {UWB_BAUDRATE}")
        print(f"Anchors configured: {ANCHOR_IDS}")
        print(f"Anchor positions: {ANCHOR_POSITIONS}")
        start = time.time()
        while time.time() - start < 15:
            distances = uwb.get_distances()
            if distances:
                print(f"[{time.time() - start:.1f}s] distances: {distances}")
            x, y, z = uwb.get_position()
            if x is not None and y is not None:
                print(f"  => position: x={x:.2f}m, y={y:.2f}m, z={z}m")
            time.sleep(0.1)
        print("UWB test done")
        return True
    except Exception as e:
        print("FAIL:", e)
        return False
    finally:
        uwb.stop()


if __name__ == "__main__":
    print("--- BU03 UWB Distance + Position Test ---")
    test_uwb()
