"""Hardware-independent conversion, validation and exclusive command ownership."""

import json
import math

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
POSITION_KEYS = tuple("arm_" + name + ".pos" for name in (*JOINTS, "gripper"))
VELOCITY_KEYS = ("x.vel", "y.vel", "theta.vel")
KEYS = POSITION_KEYS + VELOCITY_KEYS
# Speed cap (deg/s) the host writes into the arm servos for ROS commands and continuous follow.
GOAL_SPEED_KEY = "arm_goal_speed"
MAX_GOAL_SPEED = 1000.0
# Follow relays the leader's joint goals straight to the servos. A non-zero cap here
# becomes a global Goal_Speed limit on EVERY arm joint; the shoulder lift (ID 2) carries
# the whole arm and has a long travel, so a 60 deg/s cap reads as a sluggish joint that
# visibly lags the leader. 0 lifts the cap and lets the servos run at their own speed;
# targets are sent directly from the first cycle, without startup interpolation. Override with
# follow_arm_speed in config/runtime.json (passed as the bridge parameter).
FOLLOW_ARM_SPEED = 0.0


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
    def __init__(
        self,
        command_timeout=0.3,
        observation_timeout=0.5,
        max_linear=0.3,
        max_angular_deg=90.0,
        follow_arm_speed=FOLLOW_ARM_SPEED,
    ):
        for v in (command_timeout, observation_timeout, max_linear, max_angular_deg):
            if finite(v) <= 0:
                raise ValueError("Timeouts and speed limits must be positive")
        self.follow_arm_speed = finite(follow_arm_speed)
        if not 0 <= self.follow_arm_speed <= MAX_GOAL_SPEED:
            raise ValueError(f"follow_arm_speed must be in [0,{MAX_GOAL_SPEED:g}]")
        self.command_timeout, self.observation_timeout = command_timeout, observation_timeout
        self.max_linear, self.max_angular_deg = max_linear, max_angular_deg
        self.command_expires_at = float("-inf")
        self.mode, self.stopped = "ros", False
        self.state, self.observed_at = None, float("-inf")
        self.goals, self.velocity, self.commanded_at = {}, (0.0, 0.0, 0.0), float("-inf")
        self.goal_speed = 0.0
        self.armed = False
        self._estop_hold_keys = ()

    def observe(self, state, now):
        checked = {k: finite(state[k]) for k in KEYS}
        if not 0 <= checked["arm_gripper.pos"] <= 100:
            raise ValueError("Invalid gripper state")
        first_or_reconnected = self.state is None or now - self.observed_at > self.observation_timeout
        self.state, self.observed_at = checked, now
        if first_or_reconnected:
            # A reconnect never restores a motion command. A latched stop may
            # only rebuild its existing hold joints from this fresh snapshot.
            self.goals = {k: checked[k] for k in self._estop_hold_keys} if self.stopped else {}
            self.goal_speed = 0.0
            self.velocity, self.armed = (0.0, 0.0, 0.0), self.stopped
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
        self.command_expires_at = now + self.command_timeout

    def arm(self, names, positions, now, speed=0.0):
        """Joint goals in radians. `speed` (deg/s, 0 = the servos' own setting) caps how fast they are reached."""
        self._ros_command(now)
        if (
            not names
            or len(names) != len(positions)
            or len(set(names)) != len(names)
            or any(name not in JOINTS for name in names)
        ):
            raise ValueError("Expected unique named rotational joints and matching positions")
        speed = finite(speed)
        if not 0 <= speed <= MAX_GOAL_SPEED:
            raise ValueError(f"Goal speed must be in [0,{MAX_GOAL_SPEED:g}] deg/s")
        goals = {"arm_" + name + ".pos": math.degrees(finite(pos)) for name, pos in zip(names, positions)}
        self.goals.update(goals)
        self.goal_speed = speed
        self.armed = True

    def gripper(self, value, now):
        self._ros_command(now)
        value = finite(value)
        if not 0 <= value <= 100:
            raise ValueError("Gripper target must be in [0,100]")
        self.goals["arm_gripper.pos"], self.armed = value, True

    def select(self, mode, now):
        if mode not in ("ros", "follow", "record", "policy") or self.stopped:
            raise ValueError("Invalid mode or emergency stop is latched")
        self.mode = mode
        self.velocity, self.commanded_at = (0.0, 0.0, 0.0), float("-inf")
        self.goal_speed = 0.0
        # Hold only joints commanded by the previous source. Base-only use has no arm goals.
        self.goals = {k: self.state[k] for k in self.goals} if self.state else {}
        self.armed = self.state is not None

    def external(self, source, data, now, *, sampled_at=None, expires_at=None):
        sampled_at = now if sampled_at is None else sampled_at
        if (
            not isinstance(sampled_at, (int, float))
            or isinstance(sampled_at, bool)
            or not math.isfinite(sampled_at)
            or now - sampled_at < -1e-6
            or now - sampled_at > self.command_timeout
            or self.mode != source
            or self.stopped
            or self.state is None
            or now - self.observed_at > self.observation_timeout
        ):
            return False
        expires_at = sampled_at + self.command_timeout if expires_at is None else expires_at
        if (isinstance(expires_at, bool) or not isinstance(expires_at, (int, float))
                or not math.isfinite(expires_at) or expires_at <= sampled_at or now > expires_at):
            return False
        expires_at = min(expires_at, sampled_at + self.command_timeout)
        try:
            if source == "policy" and isinstance(data, dict) and data.keys() == set(VELOCITY_KEYS):
                if any(finite(value) != 0.0 for value in data.values()):
                    return False
                # A policy stop retires queued targets and carries no arm lease.
                self.goals.clear()
                self.velocity = (0.0, 0.0, 0.0)
                self.commanded_at = self.command_expires_at = float("-inf")
                self.armed = False
                return True
            if not isinstance(data, dict) or set(data) not in (set(POSITION_KEYS), set(KEYS)):
                return False
            # Official rollout homing interpolates only the six positions. Treat
            # that exact action as stationary base; partial base actions stay invalid.
            clean = {k: finite(value) for k, value in data.items()}
            if len(clean) == len(POSITION_KEYS):
                clean.update(dict.fromkeys(VELOCITY_KEYS, 0.0))
            if not 0 <= clean["arm_gripper.pos"] <= 100:
                return False
            velocity = self._limited(*(clean[k] for k in VELOCITY_KEYS))
        except (ValueError, TypeError, KeyError):
            return False
        self.goals = {k: clean[k] for k in POSITION_KEYS}
        self.goal_speed = self.follow_arm_speed if source == "follow" else 0.0
        # Follow commands may carry base velocities from the keyboard teleoperator.
        # They stay bounded by _limited() and the command_timeout watchdog: once the
        # follow process stops publishing, action() returns zero velocity within 0.3 s.
        # A follow task without keyboard input sends all-zero velocities, so the base
        # remains stationary in that case.
        self.velocity, self.commanded_at, self.armed = velocity, sampled_at, True
        self.command_expires_at = expires_at
        return True

    def follow_expired(self, now):
        return self.mode == "follow" and (
            now - self.observed_at > self.observation_timeout
            or (math.isfinite(self.commanded_at) and now > self.command_expires_at)
        )

    def estop(self, enabled, now):
        if enabled:
            if not self.stopped:
                self._estop_hold_keys = tuple(self.goals)
                fresh = self.state is not None and now - self.observed_at <= self.observation_timeout
                self.goals = {k: self.state[k] for k in self._estop_hold_keys} if fresh else {}
                self.mode, self.goal_speed = "ros", 0.0
                self.velocity, self.commanded_at = (0.0, 0.0, 0.0), float("-inf")
                self.armed = fresh
            self.stopped = True
        else:
            self.stopped = False
            self._estop_hold_keys = ()
            self.select("ros", now)
            self.goals.clear()
            self.armed = False

    def action(self, now):
        if self.stopped:
            fresh = self.state is not None and now - self.observed_at <= self.observation_timeout
            positions = self.goals if fresh else {}
            # Base zero requires no state estimate; stale arm positions must
            # never become new servo targets while the stop stays latched.
            return positions | dict.fromkeys(VELOCITY_KEYS, 0.0)
        if self.state is None or now - self.observed_at > self.observation_timeout or not self.armed:
            # A base stop needs no position estimate; never replay stale arm goals.
            return dict.fromkeys(VELOCITY_KEYS, 0.0)
        if self.mode != "ros" and math.isfinite(self.commanded_at) and now > self.command_expires_at:
            # A source lease covers its arm target as well as its base velocity.
            # Park once at measured positions; never renew an unseen old target.
            self.goals = {key: self.state[key] for key in self.goals}
            self.velocity, self.commanded_at = (0.0, 0.0, 0.0), float("-inf")
            self.command_expires_at = float("-inf")
            self.goal_speed = 0.0
        positions = self.goals
        velocity = (
            self.velocity
            if not self.stopped and now <= self.command_expires_at
            else (0.0, 0.0, 0.0)
        )
        action = positions | dict(zip(VELOCITY_KEYS, velocity))
        if self.goal_speed > 0 and not self.stopped:
            action[GOAL_SPEED_KEY] = self.goal_speed
        return action
