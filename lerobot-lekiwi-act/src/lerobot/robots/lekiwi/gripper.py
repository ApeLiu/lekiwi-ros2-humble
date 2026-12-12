"""Runtime torque and contact protection for the LeKiwi follower's ID 6."""

from dataclasses import dataclass
import logging
import math
from time import monotonic


logger = logging.getLogger(__name__)
GRIPPER_MOTOR = "arm_gripper"
GRIPPER_POSITION = GRIPPER_MOTOR + ".pos"
SAMPLE_INTERVAL = 0.1
FEEDBACK_TIMEOUT = 0.35
BUS_ERRORS = (OSError, RuntimeError, ValueError)


@dataclass(frozen=True)
class GripperConfig:
    torque_limit_percent: float = 20.0
    hold_torque_limit_percent: float = 10.0
    contact_current_ma: float = 300.0
    contact_load_percent: float = 15.0
    contact_time_s: float = 0.2
    closing_error: float = 2.0
    stationary_tolerance: float = 0.5
    hold_offset: float = 1.2

    def __post_init__(self):
        if not 0.1 <= self.hold_torque_limit_percent <= self.torque_limit_percent <= 100:
            raise ValueError("Gripper torque limits must satisfy 0.1 <= hold <= travel <= 100 (%)")
        if not math.isfinite(self.contact_current_ma) or self.contact_current_ma <= 0:
            raise ValueError("Gripper contact_current_ma must be finite and positive")
        if not 0 < self.contact_load_percent <= 100:
            raise ValueError("Gripper contact_load_percent must be in (0, 100]")
        if not math.isfinite(self.contact_time_s) or self.contact_time_s < SAMPLE_INTERVAL:
            raise ValueError(f"Gripper contact_time_s must be at least {SAMPLE_INTERVAL} s")
        if not 0 < self.stationary_tolerance < self.closing_error < 100:
            raise ValueError("Gripper stationary_tolerance must be positive and below closing_error")
        if not 0 < self.hold_offset <= self.closing_error:
            raise ValueError("Gripper hold_offset must be positive and at most closing_error")


class GripperProtection:
    def __init__(self, bus, config: GripperConfig, factory_limit: int):
        if not 1 <= factory_limit <= 1000:
            raise ValueError(f"Gripper ID 6 reports an invalid Max_Torque_Limit: {factory_limit}")
        self.bus = bus
        self.config = config
        self.travel_limit = min(round(10 * config.torque_limit_percent), factory_limit)
        self.hold_limit = min(round(10 * config.hold_torque_limit_percent), self.travel_limit)
        self.applied_limit = None
        self.contact_position = None
        self.stationary = None
        self.next_sample = self.next_log = self.next_warning = 0.0
        self.position = float(self.bus.read("Present_Position", GRIPPER_MOTOR))
        self.target: float | None = self.position
        if not 0 <= self.position <= 100:
            raise ValueError("Invalid initial gripper opening")
        self.position_at = monotonic()
        self.feedback_at = float("-inf")
        self._read_effort()  # Fail before enabling torque if this servo lacks the required feedback.
        self._set_limit(self.travel_limit)
        self.feedback_at = monotonic()
        logger.info("Gripper ID 6 Torque_Limit verified: travel=%.1f%% hold=%.1f%%", self.travel_limit / 10,
                    self.hold_limit / 10)

    def _set_limit(self, value):
        self.applied_limit = None
        self.bus.write("Torque_Limit", GRIPPER_MOTOR, value, normalize=False)
        readback = self.bus.read("Torque_Limit", GRIPPER_MOTOR, normalize=False)
        if readback != value:
            raise RuntimeError(f"Gripper ID 6 Torque_Limit readback {readback}, expected {value}")
        self.applied_limit = value

    def _read_effort(self):
        # STS current uses bit 15 for direction. The bus already decodes the load's sign bit.
        current = self.bus.read("Present_Current", GRIPPER_MOTOR, normalize=False)
        load = abs(self.bus.read("Present_Load", GRIPPER_MOTOR, normalize=False))
        if not -0x8000 <= current <= 0xFFFF or load > 1000:
            raise ValueError("Invalid gripper effort registers")
        current_magnitude = (current & 0x7FFF) if current >= 0 else abs(current)
        return current_magnitude * 6.5, load / 10

    def _write_goal(self, goal):
        self.bus.write("Goal_Position", GRIPPER_MOTOR, goal)
        self.target = goal

    def _hold_goal(self, contact_position):
        return max(0.0, contact_position - self.config.hold_offset)

    def cancel_target(self) -> None:
        # The driver captures and verifies the replacement position in raw
        # units. Observation must leave that goal alone until a new command.
        self.target = None
        self.contact_position = self.stationary = None

    def goal(self, requested: float) -> float | None:
        """Limit closing while holding or while feedback is unavailable. Opening stays available."""
        if not math.isfinite(requested):
            raise ValueError("Gripper goal must be finite")
        requested = min(100.0, max(0.0, requested))
        now = monotonic()
        if now - self.position_at > FEEDBACK_TIMEOUT:
            return None
        if self.contact_position is not None:
            release_at = min(100.0, self.contact_position + self.config.closing_error)
            if requested < release_at:
                if self.applied_limit != self.hold_limit:
                    return self.position
                return self._hold_goal(self.contact_position)
            self.contact_position = None
            self.stationary = None
            logger.info("Gripper ID 6 release requested: target=%.1f", requested)
        if now - self.feedback_at > FEEDBACK_TIMEOUT or self.applied_limit != self.travel_limit:
            return max(self.position, requested)
        return requested

    def observe(self, position: float):
        now = monotonic()
        self.position, self.position_at = position, now
        if now < self.next_sample:
            return
        self.next_sample = now + SAMPLE_INTERVAL
        try:
            current_ma, load_percent = self._read_effort()
            if now - self.feedback_at > FEEDBACK_TIMEOUT:
                self.stationary = None
            self.feedback_at = now
            if self.target is None:
                return
            at_contact = self._check_contact(now, current_ma, load_percent)
            limit = self.hold_limit if self.contact_position is not None else self.travel_limit
            if self.applied_limit != limit:
                self._set_limit(limit)
            if self.contact_position is not None:
                hold_goal = self._hold_goal(self.contact_position)
                if self.target != hold_goal:
                    self._write_goal(hold_goal)
                if at_contact:
                    logger.info(
                        "Gripper ID 6 contact: opening=%.1f current_ma=%.0f load_percent=%.1f hold_limit=%.1f%%",
                        position, current_ma, load_percent, self.hold_limit / 10,
                    )
        except BUS_ERRORS as error:
            self.feedback_at = float("-inf")
            self.stationary = None
            warn = now >= self.next_warning
            if warn:
                logger.warning("Gripper ID 6 feedback/limit error, new closing requests inhibited: %s", error)
                self.next_warning = now + 1.0
            if self.target is not None and self.target < position and (
                self.contact_position is None or self.applied_limit != self.hold_limit
            ):
                try:
                    self._write_goal(position)
                except BUS_ERRORS:
                    if warn:
                        logger.exception("Gripper ID 6 could not cancel the previous closing target")
            return
        if now >= self.next_log:
            logger.info(
                "Gripper ID 6: opening=%.1f target=%.1f current_ma=%.0f load_percent=%.1f holding=%s",
                position, self.target, current_ma, load_percent, self.contact_position is not None,
            )
            self.next_log = now + 1.0

    def _check_contact(self, now: float, current_ma: float, load_percent: float) -> bool:
        cfg = self.config
        if self.target is None or self.contact_position is not None:
            return False
        if self.position - self.target < cfg.closing_error or (
            current_ma < cfg.contact_current_ma and load_percent < cfg.contact_load_percent
        ):
            self.stationary = None
            return False
        if self.stationary is None or abs(self.position - self.stationary[0]) > cfg.stationary_tolerance:
            self.stationary = (self.position, now)
            return False
        if now - self.stationary[1] < cfg.contact_time_s:
            return False
        self.contact_position = self.position
        self.stationary = None
        return True
