import sys
import signal
import logging
from core.system import DroneSystem

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    stream=sys.stdout,
)


def main():
    system = DroneSystem()

    def sigint_handler(sig, frame):
        logging.info("Shutting down...")
        system.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, sigint_handler)
    try:
        system.start()
    except Exception as e:
        logging.critical("Fatal error: %s", e, exc_info=True)
        system.stop()


if __name__ == "__main__":
    main()
