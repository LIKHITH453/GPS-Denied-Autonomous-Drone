import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import time
from config import PIXHAWK_PORT, PIXHAWK_BAUD as PIXHAWK_BAUDRATE


def test_pixhawk():
    try:
        from pymavlink.dialects.v20 import ardupilotmega as mavlink
        from pymavlink import mavutil

        conn = mavutil.mavlink_connection(PIXHAWK_PORT, baud=PIXHAWK_BAUDRATE)
        print(f"connected to Pixhawk on {PIXHAWK_PORT}")
        start = time.time()
        while time.time() - start < 15:
            msg = conn.recv_match(blocking=False)
            if msg:
                print(f"  {msg.get_type()}: {msg}")
            time.sleep(0.05)
        conn.close()
        print("Pixhawk test done")
        return True
    except Exception as e:
        print("FAIL:", e)
        return False


def test_optical_flow():
    try:
        from pymavlink.dialects.v20 import ardupilotmega as mavlink
        from pymavlink import mavutil

        conn = mavutil.mavlink_connection(PIXHAWK_PORT, baud=PIXHAWK_BAUDRATE)
        print("listening for OPTICAL_FLOW and LOCAL_POSITION_NED...")
        start = time.time()
        while time.time() - start < 15:
            msg = conn.recv_match(
                type=["OPTICAL_FLOW", "LOCAL_POSITION_NED"], blocking=False
            )
            if msg:
                print(f"  {msg.get_type()}: {msg}")
            time.sleep(0.05)
        conn.close()
        print("optical flow test done")
        return True
    except Exception as e:
        print("FAIL:", e)
        return False


if __name__ == "__main__":
    print("--- Pixhawk MAVLink Connection Test ---")
    test_pixhawk()
    print("\n--- Optical Flow / Local Position Test ---")
    test_optical_flow()
