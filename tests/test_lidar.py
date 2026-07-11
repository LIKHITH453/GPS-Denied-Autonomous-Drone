import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import time
from drivers.lidar import RPLidarC1
from config import LIDAR_PORT, LIDAR_BAUD as LIDAR_BAUDRATE


def test_lidar():
    lidar = RPLidarC1()
    try:
        lidar.connect(LIDAR_PORT, LIDAR_BAUDRATE)
        print(f"LiDAR connected on {LIDAR_PORT} @ {LIDAR_BAUDRATE}")
        start = time.time()
        count = 0
        for scan in lidar.start_scan():
            if time.time() - start > 5:
                break
            if scan.distance > 0:
                count += 1
                if count <= 10:
                    print(
                        f"  angle={scan.angle:7.2f}  dist={scan.distance:6.0f}mm  quality={scan.quality}"
                    )
        print(f"\nGot {count} valid readings in 5 seconds")
        return True
    except Exception as e:
        print("FAIL:", e)
        return False
    finally:
        lidar.stop()
        lidar.disconnect()


if __name__ == "__main__":
    print("--- RPLidar C1 Test ---")
    test_lidar()
