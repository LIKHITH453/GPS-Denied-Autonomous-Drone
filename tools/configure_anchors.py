import serial
import serial.tools.list_ports
import sys
import time

AT_CMDS = {
    "test": b"AT\r\n",
    "getver": b"AT+GETVER\r\n",
    "getcfg": b"AT+GETCFG\r\n",
    "setcfg": lambda id_, role, ch: f"AT+SETCFG={id_},{role},{ch},1\r\n".encode(),
    "save": b"AT+SAVE\r\n",
    "restart": b"AT+RESTART\r\n",
    "restore": b"AT+RESTORE\r\n",
    "getworkmode": b"AT+GETWORKMODE\r\n",
    "setworkmode": lambda x: f"AT+SETWORKMODE={x}\r\n".encode(),
    "distance": b"AT+DISTANCE\r\n",
    "getdev": b"AT+GETDEV\r\n",
}


def list_ports():
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found.")
        return []
    print(f"\n{'#':>3}  {'Device':<20}  {'Description'}")
    print("  " + "-" * 50)
    for i, p in enumerate(ports):
        print(f"{i + 1:>3}  {p.device:<20}  {p.description}")
    return [p.device for p in ports]


def send_at(ser, cmd, expect="OK", timeout=3):
    ser.timeout = timeout
    ser.reset_input_buffer()
    ser.write(cmd)
    time.sleep(0.5)
    resp = ser.read(1024)
    decoded = resp.decode("utf-8", errors="replace").strip()
    success = expect in decoded if expect else True
    return decoded, success


def parse_getcfg(resp):
    """Parse AT+GETCFG response like:
    getcfg ID:65535, Role:0, CH:1, Rate:1, Group:1
    """
    for line in resp.split("\n"):
        line = line.strip()
        if line.startswith("getcfg"):
            parts = line.replace("getcfg ", "").split(",")
            cfg = {}
            for p in parts:
                p = p.strip()
                if ":" in p:
                    k, v = p.split(":", 1)
                    cfg[k.strip().lower()] = v.strip()
            return cfg
    return None


def configure_anchor(port, baud=115200, config=None):
    config = config or {}

    try:
        ser = serial.Serial(port, baud, timeout=2)
    except serial.SerialException as e:
        print(f"  FAILED to open {port}: {e}")
        return False

    print(f"\nConnected to {port} @ {baud} baud")
    time.sleep(0.5)
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    resp, ok = send_at(ser, AT_CMDS["test"])
    print(f"  AT test: {resp}")
    if not ok:
        print("  No AT response. Try different baud or check wiring.")
        ser.close()
        return False

    resp, _ = send_at(ser, AT_CMDS["getver"])
    print(f"  Version: {resp}")

    resp, _ = send_at(ser, AT_CMDS["getcfg"])
    print(f"  Current config: {resp}")
    cfg = parse_getcfg(resp)

    if cfg:
        role_str = "tag" if cfg.get("role") == "0" else "anchor"
        ch_str = "CH5" if cfg.get("ch") == "1" else "CH9"
        print(f"    → ID={cfg.get('id', '?')}, Role={role_str}, {ch_str}")

    if (
        config.get("id") is not None
        or config.get("role") is not None
        or config.get("ch") is not None
    ):
        new_id = config.get("id", int(cfg["id"]) if cfg and cfg.get("id") else 0)
        new_role = config.get(
            "role", int(cfg["role"]) if cfg and cfg.get("role") else 0
        )
        new_ch = config.get("ch", int(cfg["ch"]) if cfg and cfg.get("ch") else 1)
        ch_name = "CH5" if new_ch == 1 else "CH9"

        cmd = AT_CMDS["setcfg"](new_id, new_role, new_ch)
        resp, ok = send_at(ser, cmd)
        print(
            f"  Set config (ID={new_id}, Role={'tag' if new_role == 0 else 'anchor'}, {ch_name}): {resp}"
        )

        if not ok:
            print("  FAILED — check values")
            ser.close()
            return False

        resp, _ = send_at(ser, AT_CMDS["save"])
        print(f"  Save: {resp}")

        print("  Restarting anchor...")
        send_at(ser, AT_CMDS["restart"], timeout=3)

        time.sleep(2)

        try:
            ser2 = serial.Serial(port, baud, timeout=2)
            time.sleep(0.5)
            ser2.reset_input_buffer()
            resp, _ = send_at(ser2, AT_CMDS["getcfg"])
            print(f"  Verify after restart: {resp}")
            ser2.close()
        except Exception as e:
            print(f"  Verify connection failed: {e}")

    ser.close()
    print(f"  Done with {port}")
    return True


def interactive():
    while True:
        ports = list_ports()
        if not ports:
            break

        choice = input("\nSelect port number (or 0 to re-scan, q to quit): ").strip()
        if choice.lower() == "q":
            break
        if choice == "0":
            continue

        try:
            idx = int(choice) - 1
            if idx < 0 or idx >= len(ports):
                print("Invalid selection")
                continue
            port = ports[idx]
        except ValueError:
            print("Invalid input")
            continue

        ser = serial.Serial(port, 115200, timeout=2)
        time.sleep(0.3)
        ser.reset_input_buffer()
        resp, ok = send_at(ser, AT_CMDS["test"])
        ser.close()

        if not ok:
            print(f"  {port} does not respond to AT commands at 115200 baud.")
            continue

        print(f"\n=== Configuring anchor on {port} ===")
        print("Choose role:")
        print("  1 - Tag (ID=0, role=0)")
        print("  2 - Base1/Anchor0 (ID=0, role=1)")
        print("  3 - Base2/Anchor1 (ID=1, role=1)")
        print("  4 - Base3/Anchor2 (ID=2, role=1)")
        print("  5 - Base4/Anchor3 (ID=3, role=1)")
        print("  m - Manual")
        print("  s - Skip this port")
        role_choice = input("Choice: ").strip()

        configs = {
            "1": {"id": 0, "role": 0, "ch": 1, "label": "Tag (ID=0)"},
            "2": {"id": 0, "role": 1, "ch": 1, "label": "Base1/Anchor0 (ID=0)"},
            "3": {"id": 1, "role": 1, "ch": 1, "label": "Base2/Anchor1 (ID=1)"},
            "4": {"id": 2, "role": 1, "ch": 1, "label": "Base3/Anchor2 (ID=2)"},
            "5": {"id": 3, "role": 1, "ch": 1, "label": "Base4/Anchor3 (ID=3)"},
        }

        if role_choice in configs:
            cfg = configs[role_choice]
            print(f"\nWill configure as: {cfg['label']}")
            ch_name = "CH5" if cfg["ch"] == 1 else "CH9"
            print(
                f"  ID={cfg['id']}, Role={'tag' if cfg['role'] == 0 else 'anchor'}, {ch_name}"
            )
            confirm = input("Apply? (y/n): ").strip().lower()
            if confirm == "y":
                configure_anchor(port, 115200, cfg)
            else:
                print("Skipped.")
        elif role_choice == "m":
            try:
                new_id = int(input("  ID (0-10): ").strip())
                new_role = int(input("  Role (0=tag, 1=anchor): ").strip())
                new_ch = int(input("  Channel (0=CH9, 1=CH5): ").strip())
                cfg = {"id": new_id, "role": new_role, "ch": new_ch}
                configure_anchor(port, 115200, cfg)
            except ValueError:
                print("Invalid input.")
        elif role_choice == "s":
            print("Skipped.")
        else:
            print("Unknown choice.")

    print("\nDone.")


def quick_configure(port, baud, id_, role, ch=1):
    cfg = {"id": id_, "role": role, "ch": ch}
    return configure_anchor(port, baud, cfg)


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "--quick":
        port = sys.argv[2]
        baud = int(sys.argv[3]) if len(sys.argv) > 3 else 115200
        id_ = int(sys.argv[4]) if len(sys.argv) > 4 else 0
        role = int(sys.argv[5]) if len(sys.argv) > 5 else 1
        ch = int(sys.argv[6]) if len(sys.argv) > 6 else 1
        quick_configure(port, baud, id_, role, ch)
    else:
        print("BU03 Anchor Configuration Tool")
        print("=" * 40)
        print("\nConnect one anchor at a time via USB Type-C.")
        print("Each anchor shows as a serial port (/dev/ttyUSB*).")
        interactive()
