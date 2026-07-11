import time
import logging

from core.state import FailsafeLevel

logger = logging.getLogger(__name__)


class FailSafe:
    def __init__(self, config):
        self.config = config
        self.level = FailsafeLevel.NOMINAL
        self.return_to_launch = False
        self.reason = ""

    def update(self, state):
        level = FailsafeLevel.NOMINAL
        reason = ""
        rtl = False

        now = time.time()

        hb_elapsed = now - state.last_heartbeat_time
        uwb_elapsed = now - state.last_uwb_time
        lidar_elapsed = now - state.last_lidar_time

        if hb_elapsed > self.config.HEARTBEAT_LOSS_TIMEOUT:
            level = FailsafeLevel.CRITICAL
            reason = f"Heartbeat lost for {hb_elapsed:.1f}s"
            rtl = True
            self._transition(level, reason)
            self.return_to_launch = rtl
            state.failsafe_level = level
            return

        if uwb_elapsed > self.config.UWB_LOSS_TIMEOUT:
            level = FailsafeLevel.CAUTION
            reason = f"UWB lost for {uwb_elapsed:.1f}s"
            rtl = True
            self._transition(level, reason)
            self.return_to_launch = rtl
            state.failsafe_level = level
            return

        if (
            state.battery_pct >= 0
            and state.battery_pct < self.config.BATT_LOW_THRESHOLD
        ):
            level = FailsafeLevel.CAUTION
            rtl = True
            reason = f"Low battery ({state.battery_pct:.0f}%)"
            self._transition(level, reason)
            self.return_to_launch = rtl
            state.failsafe_level = level
            return

        if lidar_elapsed > self.config.LIDAR_TIMEOUT:
            level = FailsafeLevel.DEGRADED
            reason = f"LiDAR lost for {lidar_elapsed:.1f}s"

        if state.optical_flow_quality < 30 and level == FailsafeLevel.NOMINAL:
            level = FailsafeLevel.DEGRADED
            reason = f"Low optical flow quality ({state.optical_flow_quality})"

        self._transition(level, reason)
        self.return_to_launch = rtl
        state.failsafe_level = level

    def _transition(self, level, reason):
        if level != self.level or reason != self.reason:
            old = self.level
            self.level = level
            self.reason = reason
            logger.warning("Failsafe transition: %s -> %s — %s", old, level, reason)

    def is_safe(self):
        return self.level in (FailsafeLevel.NOMINAL, FailsafeLevel.DEGRADED)

    def is_manual(self, state):
        return state.flight_mode in ("MANUAL", "STABILIZE", "ACRO", "RTL")
