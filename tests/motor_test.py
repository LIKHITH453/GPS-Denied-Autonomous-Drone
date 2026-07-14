import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import time
import logging
from pymavlink import mavutil

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

MOTOR_TEST = 209


def wait_conn(conn, timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg:
            mode = msg.custom_mode
            armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            logger.info("Heartbeat: mode=%d, armed=%s", mode, armed)
            return True
    logger.error("No heartbeat within %ds", timeout)
    return False


def set_mode(conn, mode="GUIDED"):
    mode_id = conn.mode_mapping()[mode]
    conn.mav.set_mode_send(
        conn.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id
    )
    ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    if ack:
        logger.info("Mode %s: result=%d", mode, ack.result)
    time.sleep(0.5)


def arm(conn):
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    if ack:
        logger.info("Arm: result=%d", ack.result)
    conn.motors_armed_wait()
    logger.info("Motors armed")


def disarm(conn):
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    if ack:
        logger.info("Disarm: result=%d", ack.result)
    conn.motors_disarmed_wait()
    logger.info("Motors disarmed")


def motor_test(conn, motor_num, throttle=0.15, duration=2.0):
    logger.info(
        "Testing motor %d at %.0f%% throttle for %.1fs",
        motor_num,
        throttle * 100,
        duration,
    )
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        MOTOR_TEST,
        0,
        motor_num,
        0,
        int(throttle * 100),
        int(duration * 1000),
        0,
        0,
        0,
    )
    ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    if ack:
        logger.info("Motor %d test: result=%d", motor_num, ack.result)
    time.sleep(duration + 0.5)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyAMA0"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 921600

    logger.info("Connecting to Pixhawk on %s @ %d...", port, baud)
    conn = mavutil.mavlink_connection(port, baud=baud)

    if not wait_conn(conn):
        sys.exit(1)

    set_mode(conn, "GUIDED")
    arm(conn)

    try:
        for m in range(4):
            input(f"Press Enter to test motor {m} (15% throttle, 2s)...")
            motor_test(conn, m, throttle=0.15, duration=2.0)
    except KeyboardInterrupt:
        logger.info("Interrupted")

    logger.info("Disarming...")
    disarm(conn)
    logger.info("Motor test complete")


if __name__ == "__main__":
    main()
