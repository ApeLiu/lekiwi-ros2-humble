"""Hardware-independent conversion, validation and exclusive command ownership."""

import json
import math

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
POSITION_KEYS = tuple("arm_" + name + ".pos" for name in (*JOINTS, "gripper"))
VELOCITY_KEYS = ("x.vel", "y.vel", "theta.vel")
KEYS = POSITION_KEYS + VELOCITY_KEYS


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Values must be finite numbers")
    return float(value)


def parse_header(frames):
    try:
        if not frames:
            raise ValueError("Empty observation")
        header = json.loads(frames[0])
        names = header["_cams"]
        if (
            not isinstance(names, list)
            or len(names) != len(set(names))
            or any(name not in ("front", "wrist") for name in names)
            or len(frames) != len(names) + 1
        ):
            raise ValueError("Invalid camera list/frame count")
        state = {key: finite(header[key]) for key in KEYS}
        if not 0 <= state["arm_gripper.pos"] <= 100:
            raise ValueError("Gripper state must be in [0,100]")
        return state, names
    except (KeyError, TypeError, json.JSONDecodeError, UnicodeError) as exc:
        raise ValueError("Malformed host observation") from exc


class Controller:
    def __init__(self, command_timeout=0.3, observation_timeout=0.5, max_linear=0.3, max_angular_deg=90.0):
        for v in (command_timeout, observation_timeout, max_linear, max_angular_deg):
            if finite(v) <= 0:
                raise ValueError("Timeouts and speed limits must be positive")
        self.command_timeout, self.observation_timeout = command_timeout, observation_timeout
        self.max_linear, self.max_angular_deg = max_linear, max_angular_deg
        self.mode, self.stopped = "ros", False
        self.state, self.observed_at = None, float("-inf")
        self.goals, self.velocity, self.commanded_at = {}, (0.0, 0.0, 0.0), float("-inf")
        self.armed = False

    def observe(self, state, now):
        checked = {k: finite(state[k]) for k in KEYS}
        if not 0 <= checked["arm_gripper.pos"] <= 100:
            raise ValueError("Invalid gripper state")
        first_or_reconnected = self.state is None or now - self.observed_at > self.observation_timeout
        self.state, self.observed_at = checked, now
        if first_or_reconnected:
            self.goals = {k: checked[k] for k in POSITION_KEYS}
            self.velocity, self.armed = (0.0, 0.0, 0.0), False
            self.commanded_at = float("-inf")

    def _ros_command(self, now):
        if self.mode != "ros" or self.stopped:
            raise ValueError("ROS control is inactive or emergency stop is latched")
        if self.state is None or now - self.observed_at > self.observation_timeout:
            raise ValueError("No fresh host observation")

    def _limited(self, x, y, theta):
        x, y, theta = finite(x), finite(y), finite(theta)
        norm = math.hypot(x, y)
        if norm > self.max_linear:
            x, y = x * self.max_linear / norm, y * self.max_linear / norm
        return x, y, max(-self.max_angular_deg, min(theta, self.max_angular_deg))

    def twist(self, x, y, angular_radians, now):
        self._ros_command(now)
        velocity = self._limited(x, y, math.degrees(finite(angular_radians)))
        self.velocity, self.commanded_at, self.armed = velocity, now, True

    def arm(self, names, positions, now):
        self._ros_command(now)
        if (
            not names
            or len(names) != len(positions)
            or len(set(names)) != len(names)
            or any(name not in JOINTS for name in names)
        ):
            raise ValueError("Expected unique named rotational joints and matching positions")
        goals = {"arm_" + name + ".pos": math.degrees(finite(pos)) for name, pos in zip(names, positions)}
        self.goals.update(goals)
        self.armed = True

    def gripper(self, value, now):
        self._ros_command(now)
        value = finite(value)
        if not 0 <= value <= 100:
            raise ValueError("Gripper target must be in [0,100]")
        self.goals["arm_gripper.pos"], self.armed = value, True

    def select(self, mode, now):
        if mode not in ("ros", "record", "teleop", "policy") or self.stopped:
            raise ValueError("Invalid mode or emergency stop is latched")
        self.mode = mode
        self.velocity, self.commanded_at = (0.0, 0.0, 0.0), float("-inf")
        self.goals = {k: self.state[k] for k in POSITION_KEYS} if self.state else {}
        self.armed = self.state is not None

    def external(self, source, data, now):
        if (
            self.mode != source
            or self.stopped
            or self.state is None
            or now - self.observed_at > self.observation_timeout
        ):
            return False
        try:
            # Official policy teardown homes only the six arm positions. Accept
            # that exact payload in policy mode and stop the base during homing.
            if source == "policy" and isinstance(data, dict) and set(data) == set(POSITION_KEYS):
                data = data | dict.fromkeys(VELOCITY_KEYS, 0.0)
            clean = {k: finite(data[k]) for k in KEYS}
            if not 0 <= clean["arm_gripper.pos"] <= 100:
                return False
            velocity = self._limited(*(clean[k] for k in VELOCITY_KEYS))
        except (ValueError, TypeError, KeyError):
            return False
        self.goals = {k: clean[k] for k in POSITION_KEYS}
        self.velocity, self.commanded_at, self.armed = velocity, now, True
        return True

    def estop(self, enabled, now):
        if enabled:
            self.select("ros", now) if not self.stopped else None
            self.stopped = True
        else:
            self.stopped = False
            self.select("ros", now)
            self.armed = False

    def action(self, now):
        if self.state is None or now - self.observed_at > self.observation_timeout or not self.armed:
            return None
        positions = {k: self.state[k] for k in POSITION_KEYS} if self.stopped else self.goals.copy()
        velocity = (
            self.velocity
            if not self.stopped and now - self.commanded_at <= self.command_timeout
            else (0.0, 0.0, 0.0)
        )
        return positions | dict(zip(VELOCITY_KEYS, velocity))
