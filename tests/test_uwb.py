import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import time
from drivers.uwb import UWBReader
from config import UWB_PORT, UWB_BAUD as UWB_BAUDRATE


def test_uwb():
    uwb = UWBReader()
    try:
        uwb.connect(UWB_PORT, UWB_BAUDRATE)
        print(f"UWB reader started on {UWB_PORT} @ {UWB_BAUDRATE}")
        print("Expecting BU03 binary packets (header: CmdM:4)")
        start = time.time()
        while time.time() - start < 15:
            x, y = uwb.get_position()
            if x is not None and y is not None:
                ts = time.time() - start
                print(f"[{ts:.1f}s] position: x={x:.2f}m, y={y:.2f}m")
            time.sleep(0.1)
        print("UWB test done")
        return True
    except Exception as e:
        print("FAIL:", e)
        return False
    finally:
        uwb.stop()


if __name__ == "__main__":
    print("--- BU03 UWB Binary Protocol Test ---")
    print("(reads CmdM:4 packets, extracts Pos_TagX/Y)")
    test_uwb()
