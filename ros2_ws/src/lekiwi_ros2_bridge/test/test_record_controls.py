"""Lifecycle regressions at the worker's hardware and dataset boundaries."""

from pathlib import Path
from queue import Queue
import runpy
import sys
import types

import pytest

from lerobot.utils import keyboard_input


@pytest.fixture
def recording(tmp_path, monkeypatch):
    worker = runpy.run_path(str(Path(__file__).parents[3] / "runtime/task_runner.py"))
    state = types.SimpleNamespace(
        worker=worker, handlers={}, lifecycle=[], devices=[], calls=[], saved=[], pending=[],
        phases=[], listener_hook=None, connect_hook=None, save_hook=None, save_error=None, clear_error=None,
        cameras={"front": object(), "wrist": object()},
    )
    monkeypatch.setattr(worker["signal"], "signal", lambda sig, fn: state.handlers.update({sig: fn}))

    class Device:
        def __init__(self, config):
            self.config = config
            self.is_connected = False
            self.is_calibrated = True
            self.calibration = {"calibrated": True}
            arm_keys = ["arm_" + joint + ".pos" for joint in
                        ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")]
            self.action_features = dict.fromkeys(arm_keys + ["x.vel", "y.vel", "theta.vel"], float)
            self.observation_features = self.action_features | {"front": (4, 4, 3), "wrist": (4, 4, 3)}
            self.name = "lekiwi_client"
            self.event_queue = Queue()
            state.devices.append(self)

        def connect(self, **kwargs):
            self.is_connected = True
            if state.connect_hook:
                state.connect_hook(self)

        def disconnect(self):
            self.is_connected = False
            state.lifecycle.append("disconnect")

    class Keyboard(Device):
        def get_action(self):
            if not self.is_connected:
                raise RuntimeError("keyboard is not connected")
            return {"w": None}

        def _on_release(self, key):
            # Mirrors vendor behavior; local worker must prevent Esc's early disconnect.
            key = getattr(key, "char", key)
            self.event_queue.put((key, False))
            if key == "esc":
                self.disconnect()

    class Dataset:
        @classmethod
        def create(cls, **kwargs):
            assert kwargs["features"]["action"]["shape"] == (6,)
            assert kwargs["features"]["observation.state"]["shape"] == (6,)
            assert not any(name.endswith(".vel") for name in kwargs["features"]["action"]["names"])
            state.dataset_options = kwargs
            state.dataset = cls()
            return state.dataset

        def has_pending_frames(self):
            return bool(state.pending)

        def save_episode(self):
            state.lifecycle.append("save")
            if state.save_error:
                raise state.save_error
            if state.save_hook:
                state.save_hook()
            state.saved.append(state.pending.copy())
            state.pending.clear()

        def clear_episode_buffer(self):
            state.lifecycle.append("discard")
            if state.clear_error:
                raise state.clear_error
            state.pending.clear()

        def finalize(self):
            state.lifecycle.append("finalize")

    class Listener:
        def stop(self):
            state.lifecycle.append("listener_stop")

    def create_key_listener(dispatch, **kwargs):
        state.dispatch = dispatch
        return Listener()

    # Keep the real key-to-recording-event mapping; replace only its OS backend.
    monkeypatch.setattr(keyboard_input, "create_key_listener", create_key_listener)

    def init_keyboard_listener():
        listener, state.events = keyboard_input.init_keyboard_listener()
        if state.listener_hook:
            state.listener_hook()
        return listener, state.events

    def record_loop(**kwargs):
        state.calls.append("record" if "dataset" in kwargs else "reset")
        state.common = kwargs
        assert isinstance(kwargs["teleop"], list) and len(kwargs["teleop"]) == 2
        # The real vendor loop consumes this flag on early exit.
        if kwargs["events"]["exit_early"]:
            kwargs["events"]["exit_early"] = False
            return
        assert state.phases, "Worker started an unexpected recording/reset phase"
        phase = state.phases.pop(0)
        phase(kwargs)
        kwargs["events"]["exit_early"] = False

    config = lambda **kw: types.SimpleNamespace(**kw)
    arm_dataset_features = runpy.run_path(str(
        Path(__file__).parents[3] / "runtime/lekiwi_recording.py"
    ))["arm_dataset_features"]
    stubs = {
        "lerobot.configs.video": dict(RGBEncoderConfig=config),
        "lerobot.datasets": dict(LeRobotDataset=Dataset),
        "lerobot.processor": dict(make_default_processors=lambda: (None, None, None)),
        "lerobot.robots.lekiwi": dict(LeKiwiClient=Device, LeKiwiClientConfig=config),
        "lekiwi_recording": dict(arm_dataset_features=arm_dataset_features, record_loop=record_loop, validate_record_rates=runpy.run_path(
            str(Path(__file__).parents[3] / "runtime/lekiwi_recording.py")
        )["validate_record_rates"]),
        "lerobot.teleoperators.keyboard": dict(KeyboardTeleop=Keyboard, KeyboardTeleopConfig=config),
        "lerobot.teleoperators.so_leader": dict(SO101Leader=Device, SO101LeaderConfig=config),
        "lerobot.utils.constants": dict(ACTION="action", OBS_STR="observation"),
        "lerobot.utils.feature_utils": dict(hw_to_dataset_features=lambda *a: {}),
        "lerobot.utils.keyboard_input": dict(init_keyboard_listener=init_keyboard_listener),
        "start_host": dict(camera_configs=lambda cfg: state.cameras),
    }
    for full, attrs in stubs.items():
        parts = full.split(".")
        for i in range(1, len(parts)):
            name = ".".join(parts[:i])
            if name not in sys.modules:
                package = types.ModuleType(name)
                package.__path__ = []
                monkeypatch.setitem(sys.modules, name, package)
        stub = types.ModuleType(full)
        stub.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, full, stub)
    state.cfg = dict(
        dataset_root=str(tmp_path / "data"), task="Move an object", robot_id="lekiwi",
        leader_port="fake", leader_id="leader", dataset_repo_id="local/test", fps=30,
        episodes=1, episode_time_s=30.0, reset_time_s=2.0,
        front_camera="/dev/video0", wrist_camera="/dev/video2", front_rotation=180, wrist_rotation=90,
    )
    state.run = lambda: worker["record"](state.cfg, 5565, 5566)
    return state


def capture(state, label, **events):
    def phase(kwargs):
        state.pending.append(label)
        kwargs["events"].update(events)
    return phase


@pytest.mark.parametrize("end_early", [False, True])
def test_save_commits_before_reset_motion(recording, end_early):
    s = recording
    s.cfg["episodes"] = 2

    def reset(kwargs):
        assert s.saved == [["first"]]
        assert not s.pending
        assert kwargs["control_time_s"] == 2.0
        assert kwargs["reset_phase"]

    s.phases = [capture(s, "first", exit_early=end_early), reset, capture(s, "second")]
    s.run()
    assert s.saved == [["first"], ["second"]]
    assert s.calls == ["record", "reset", "record"]


def test_r_at_reset_boundary_cannot_discard_or_poison_a_take(recording):
    s = recording
    s.cfg["episodes"] = 2
    s.phases = [
        capture(s, "first"),
        lambda kw: kw["events"].update(rerecord_episode=True, exit_early=True),
        capture(s, "second"),
    ]
    s.run()
    assert s.saved == [["first"], ["second"]]
    assert s.calls == ["record", "reset", "record"]
    assert "discard" not in s.lifecycle


@pytest.mark.parametrize("key", ["n", "r", "q", "signal"])
def test_key_during_save_leaves_committed_data_and_no_stale_next_action(recording, key):
    s = recording
    s.cfg["episodes"] = 2

    def during_first_save():
        if s.saved:
            return
        if key == "signal":
            s.handlers[s.worker["signal"].SIGTERM](None, None)
        else:
            s.events.update(
                exit_early=True, stop_recording=key == "q", rerecord_episode=key == "r",
                next_requested=key == "n",
            )

    def reset_after_save(kwargs):
        assert not kwargs["events"].get("next_requested", False)

    s.save_hook = during_first_save
    s.phases = [capture(s, "first")]
    if key in ("n", "r"):
        s.phases.extend([reset_after_save, capture(s, "second")])
    s.run()
    if key in ("n", "r"):
        assert s.saved == [["first"], ["second"]]
        assert s.calls == ["record", "reset", "record"]
    else:
        assert s.saved == [["first"]]
        assert s.calls == ["record"]
    assert "discard" not in s.lifecycle


def test_r_during_record_discards_and_does_not_consume_episode_count(recording):
    s = recording
    s.phases = [capture(s, "rejected", rerecord_episode=True), lambda kw: None, capture(s, "accepted")]
    s.run()
    assert s.saved == [["accepted"]]
    assert s.calls == ["record", "reset", "record"]


def test_empty_episode_does_not_consume_requested_episode_count(recording):
    s = recording
    s.cfg["episodes"] = 2
    s.phases = [lambda kw: None, capture(s, "first"), lambda kw: None, capture(s, "second")]
    s.run()
    assert s.saved == [["first"], ["second"]]
    assert s.calls == ["record", "record", "reset", "record"]


def test_quit_during_reset_preserves_committed_episode_and_stops(recording):
    s = recording
    s.cfg["episodes"] = 2
    s.phases = [capture(s, "accepted"), lambda kw: kw["events"].update(stop_recording=True, exit_early=True)]
    s.run()
    assert s.saved == [["accepted"]]
    assert s.calls == ["record", "reset"]


@pytest.mark.parametrize("when", ["connect", "listener"])
def test_signal_before_listener_returns_remains_latched(recording, when):
    s = recording
    interrupt = lambda *_: s.handlers[s.worker["signal"].SIGTERM](None, None)
    if when == "connect":
        s.connect_hook = interrupt
    else:
        s.listener_hook = interrupt
    s.run()
    assert s.calls == []
    assert s.saved == []
    assert s.lifecycle.count("listener_stop") == 1
    assert all(not device.is_connected for device in s.devices)


def test_recording_error_salvages_valid_pending_and_finalizes(recording):
    s = recording
    def fail(kwargs):
        s.pending.append("valid frame")
        raise RuntimeError("observation failed")
    s.phases = [fail]
    with pytest.raises(RuntimeError, match="observation failed"):
        s.run()
    assert s.saved == [["valid frame"]]
    assert s.lifecycle.count("finalize") == 1
    assert s.lifecycle.count("listener_stop") == 1
    assert all(not device.is_connected for device in s.devices)


def test_failed_save_is_not_retried_on_error(recording):
    s = recording
    s.cfg["episodes"] = 2
    s.phases = [capture(s, "valid frame"), lambda kw: None]
    s.save_error = RuntimeError("encoder failed")
    with pytest.raises(RuntimeError, match="encoder failed"):
        s.run()
    assert s.lifecycle.count("save") == 1
    assert s.calls == ["record"]
    assert s.lifecycle.count("finalize") == 1
    assert s.lifecycle.count("listener_stop") == 1


def test_discarded_episode_is_not_salvaged_if_clearing_fails(recording):
    s = recording
    s.phases = [capture(s, "rejected", rerecord_episode=True), lambda kw: None]
    s.clear_error = RuntimeError("discard failed")
    with pytest.raises(RuntimeError, match="discard failed"):
        s.run()
    assert s.saved == []
    assert "save" not in s.lifecycle
    assert s.lifecycle.count("finalize") == 1


def test_record_client_uses_configured_cameras(recording):
    s = recording
    def check(kwargs):
        config = kwargs["robot"].config
        assert config.cameras is s.cameras
        assert config.polling_timeout_ms == 0
        assert config.observation_timeout_s == 0.5
        assert kwargs["control_hz"] == 60.0
        s.pending.append("frame")
    s.phases = [check]
    s.run()


def test_esc_release_keeps_base_keyboard_connected_until_graceful_cleanup(recording):
    s = recording
    def press_esc(kwargs):
        keyboard = kwargs["teleop"][1]
        keyboard._on_release("esc")
        assert keyboard.is_connected, "Esc must not disconnect the keyboard before record_loop exits"
        assert keyboard.event_queue.get_nowait() == ("esc", False)
        s.pending.append("valid frame")
        kwargs["events"].update(stop_recording=True, exit_early=True)
    s.phases = [press_esc]
    s.run()
    assert s.saved == [["valid frame"]]


def test_reset_error_leaves_one_already_committed_take(recording):
    s = recording
    s.cfg["episodes"] = 2

    def fail(kwargs):
        s.events.update(rerecord_episode=True, exit_early=True)
        raise RuntimeError("reset failed")

    s.phases = [capture(s, "first"), fail]
    with pytest.raises(RuntimeError, match="reset failed"):
        s.run()
    assert s.saved == [["first"]]
    assert s.lifecycle.count("save") == 1
    assert "discard" not in s.lifecycle


def test_reset_error_does_not_salvage_r_rejected_frames(recording):
    s = recording
    def fail(kwargs):
        raise RuntimeError("reset failed")
    s.phases = [capture(s, "rejected", rerecord_episode=True), fail]
    with pytest.raises(RuntimeError, match="reset failed"):
        s.run()
    assert s.saved == []
    assert "save" not in s.lifecycle
    assert s.lifecycle.count("finalize") == 1


def test_unavailable_base_keyboard_allows_arm_recording_with_zero_base_keys(recording):
    s = recording
    def no_desktop(kwargs):
        keyboard = kwargs["teleop"][1]
        keyboard.is_connected = False
        assert keyboard.get_action() == {}
        s.pending.append("arm-only frame")
    s.phases = [no_desktop]
    s.run()
    assert s.saved == [["arm-only frame"]]
    assert s.lifecycle.count("finalize") == 1


def test_available_base_keyboard_keeps_forward_keys(recording):
    s = recording
    def with_desktop(kwargs):
        assert kwargs["teleop"][1].get_action() == {"w": None}
        s.pending.append("frame")
    s.phases = [with_desktop]
    s.run()
    assert s.saved == [["frame"]]


def test_keyboard_interrupt_salvages_pending_before_finalize(recording):
    s = recording
    def interrupted(kwargs):
        s.pending.append("valid frame")
        raise KeyboardInterrupt
    s.phases = [interrupted]
    with pytest.raises(KeyboardInterrupt):
        s.run()
    assert s.saved == [["valid frame"]]
    assert s.lifecycle.index("save") < s.lifecycle.index("finalize")
    assert all(not device.is_connected for device in s.devices)


def test_record_resolves_relative_dataset_against_project(recording):
    s = recording
    s.cfg["dataset_root"] = "data/test-relative-recording"
    s.phases = [capture(s, "frame")]
    s.run()
    expected = Path(__file__).parents[4] / "data/test-relative-recording"
    assert s.dataset_options["root"] == expected


@pytest.mark.parametrize("key,value", [
    ("fps", 0), ("fps", 30.5), ("fps", True),
    ("episodes", -1), ("episodes", 1.5), ("episodes", False),
    ("episode_time_s", 0), ("episode_time_s", float("nan")),
    ("reset_time_s", -1), ("reset_time_s", float("inf")),
    ("follow_hz", 0), ("follow_hz", float("nan")), ("follow_hz", 10),
])
def test_invalid_recording_timing_fails_before_devices(recording, key, value):
    s = recording
    s.cfg[key] = value
    s.phases = [capture(s, "frame")] * 3
    with pytest.raises(ValueError, match=key if key != "follow_hz" else "control_hz|follow_hz"):
        s.run()
    assert s.devices == []


@pytest.mark.parametrize("key", ["n", "right", "N"])
def test_next_key_ends_recording_and_reset_without_stopping(recording, key):
    s = recording
    s.cfg["episodes"] = 2
    def next_record(kwargs):
        s.pending.append("first")
        s.dispatch(key)
        assert kwargs["events"]["exit_early"]
        assert not kwargs["events"]["stop_recording"]
    def next_reset(kwargs):
        s.dispatch(key)
        assert kwargs["events"]["exit_early"]
    s.phases = [next_record, next_reset, capture(s, "second")]
    s.run()
    assert s.saved == [["first"], ["second"]]
    assert s.calls == ["record", "reset", "record"]


@pytest.mark.parametrize("key", ["r", "left", "R"])
def test_rerecord_key_discards_and_retries(recording, key):
    s = recording
    def reject(kwargs):
        s.pending.append("rejected")
        s.dispatch(key)
        assert kwargs["events"]["exit_early"]
    s.phases = [reject, lambda kwargs: None, capture(s, "accepted")]
    s.run()
    assert s.saved == [["accepted"]]


@pytest.mark.parametrize("key", ["q", "esc", "Q"])
def test_quit_key_saves_partial_episode_and_stops(recording, key):
    s = recording
    s.cfg["episodes"] = 2
    def quit(kwargs):
        s.pending.append("partial")
        s.dispatch(key)
        assert kwargs["events"]["exit_early"]
    s.phases = [quit]
    s.run()
    assert s.saved == [["partial"]]
    assert s.calls == ["record"]


def test_invalid_timing_prefix_is_never_salvaged_after_loop_failure(recording):
    s = recording
    def invalid_take(kwargs):
        s.pending.append("invalid frame")
        kwargs["events"]["invalid_timing"] = True
        raise RuntimeError("Recording cadence missed a sample")
    s.phases = [invalid_take]
    with pytest.raises(RuntimeError, match="cadence"):
        s.run()
    assert s.saved == []
    assert "save" not in s.lifecycle
    assert s.lifecycle.count("finalize") == 1
