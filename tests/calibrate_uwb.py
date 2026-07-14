import sys, os, time, struct

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import serial

HEADER = b"CmdM:4"
DATA_LEN = 91
TOTAL_LEN = 6 + 1 + DATA_LEN + 1 + 2

ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0.5)
time.sleep(0.5)
ser.reset_input_buffer()
buf = b""
last_timer = 0

print("=== BU03 Slot Distance Calibration ===")
print("Walk tag to each anchor. Shortest slot = that anchor.")
print("Slots shown: [0, 1, 2, 3, 4, 5, 6, 7]")
print("Press Ctrl+C to stop", flush=True)

while True:
    try:
        chunk = ser.read(4096)
        if not chunk:
            continue
        buf += chunk
        while True:
            idx = buf.find(HEADER)
            if idx < 0:
                if len(buf) > 500:
                    buf = b""
                break
            if idx > 0:
                buf = buf[idx:]
            if len(buf) < TOTAL_LEN:
                break
            if buf[6] != DATA_LEN:
                buf = buf[1:]
                continue
            pkt = buf[:TOTAL_LEN]
            buf = buf[TOTAL_LEN:]
            payload = pkt[7 : 7 + DATA_LEN]
            timer = struct.unpack("<I", payload[0:4])[0]
            if timer == last_timer:
                continue
            last_timer = timer

            slots = {}
            for s in range(8):
                offset = 43 + s * 4
                d_mm = struct.unpack("<I", payload[offset : offset + 4])[0]
                if 100 < d_mm < 10000:
                    slots[s] = round(d_mm / 1000.0, 3)

            ts = time.strftime("%H:%M:%S")
            print(f"[{ts}] {slots}", flush=True)
    except KeyboardInterrupt:
        print("\nDone")
        break
    except Exception as e:
        print(f"Error: {e}")

ser.close()
