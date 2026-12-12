"""Direct control and dataset sampling run at separate rates on one thread."""

from contextlib import nullcontext
import importlib.util
from pathlib import Path
from threading import get_ident
from types import SimpleNamespace

import numpy as np
import pytest

from lerobot.utils.errors import DeviceNotConnectedError


def load_loop():
    path = Path(__file__).parents[3] / "runtime/lekiwi_recording.py"
    assert path.exists(), "LeKiwi recording needs independent control and dataset cadence"
    spec = importlib.util.spec_from_file_location("lekiwi_recording", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def exercise(monkeypatch, *, control_hz=60.0, fps=30, reset=False, fail_after=None,
             interrupt_at=None, work_s=0.0, timeout=0.5):
    module = load_loop()
    clock = [0.0]
    sent, reads, frames, threads, rates = [], [], [], [], []
    positions = ["arm_" + name + ".pos" for name in
                 ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")]
    keys = positions + ["x.vel", "y.vel", "theta.vel"]
    events = dict(exit_early=False, stop_recording=False, rerecord_episode=False)

    class Robot:
        action_features = dict.fromkeys(keys, float)
        observation_features = action_features | {"front": (4, 5, 3)}
        config = SimpleNamespace(observation_timeout_s=timeout)

        def get_observation(self):
            threads.append(get_ident())
            if fail_after is not None and clock[0] + 1e-9 >= fail_after:
                raise DeviceNotConnectedError("Observation stream expired")
            reads.append(clock[0])
            self.last_observation_at = clock[0]
            return dict.fromkeys(keys, 0.0) | {keys[0]: clock[0], "front": np.zeros((4, 5, 3), np.uint8)}

        def send_action(self, action):
            threads.append(get_ident())
            sent.append((clock[0], dict(action)))
            if interrupt_at and len(sent) == interrupt_at:
                events["exit_early"] = True
                events["rerecord_episode"] = True
            clock[0] += work_s
            return action

        def _from_keyboard_to_base_action(self, pressed):
            return dict.fromkeys(keys[-3:], 0.0) | {"x.vel": 0.1 if "w" in pressed else 0.0}

    class Leader:
        def get_action(self):
            threads.append(get_ident())
            return {key.removeprefix("arm_"): 40.0 for key in positions}

    class Keyboard:
        def get_action(self):
            threads.append(get_ident())
            return {"w": None}

    class Timer:
        def __init__(self, hz, **kwargs):
            rates.append(hz)
            self.hz = hz

        def tick(self):
            self.started = clock[0]

        def section(self, name):
            return nullcontext()

        def wait(self):
            clock[0] = max(clock[0], self.started + 1 / self.hz)

        def log_run_summary(self):
            pass

    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(module, "CycleTimer", Timer)
    robot = Robot()
    features = module.arm_dataset_features(robot, ("front",))
    dataset = SimpleNamespace(fps=fps, features=features, add_frame=frames.append)
    state = SimpleNamespace(sent=sent, reads=reads, frames=frames, threads=threads, rates=rates, events=events)
    state.run = lambda: module.record_loop(
        robot=robot, events=events, fps=fps, control_hz=control_hz,
        teleop=[Leader(), Keyboard()], teleop_action_processor=lambda pair: pair[0],
        robot_action_processor=lambda pair: pair[0], robot_observation_processor=lambda obs: obs,
        dataset=None if reset else dataset, control_time_s=1.0, single_task="Move an object", display_data=False,
    )
    return state


@pytest.mark.parametrize("control_hz,fps", [(60, 30), (120, 30), (60, 24), (30, 30)])
def test_control_rate_is_independent_of_dataset_fps(monkeypatch, control_hz, fps):
    state = exercise(monkeypatch, control_hz=control_hz, fps=fps)
    state.run()
    assert len(state.sent) == control_hz
    assert len(state.frames) == fps
    assert state.rates == [control_hz]
    assert len(state.reads) == fps
    assert set(state.threads) == {get_ident()}
    assert state.sent[0][1]["arm_elbow_flex.pos"] == 40.0
    assert all(command["x.vel"] == 0.1 for _, command in state.sent)
    assert all(frame["action"][0].item() == 40.0 for frame in state.frames)


def test_reset_phase_still_drives_60hz_without_adding_frames(monkeypatch):
    state = exercise(monkeypatch, reset=True)
    state.run()
    assert len(state.sent) == 60
    assert not state.frames


def test_rerecord_interrupt_exits_control_and_preserves_discard_flag(monkeypatch):
    state = exercise(monkeypatch, interrupt_at=4)
    state.run()
    assert len(state.sent) == 4 and len(state.frames) == 2
    assert state.events["rerecord_episode"]
    assert not state.events["exit_early"]


def test_stream_failure_stops_before_new_actions_or_frames_are_added(monkeypatch):
    state = exercise(monkeypatch, fail_after=0.1)
    with pytest.raises(DeviceNotConnectedError, match="expired"):
        state.run()
    assert len(state.sent) == 6 and len(state.frames) == 3
    assert max(instant for instant, _ in state.sent) < 0.1


def test_low_dataset_fps_does_not_delay_freshness_checks(monkeypatch):
    state = exercise(monkeypatch, fps=1, fail_after=0.25, timeout=0.5)
    with pytest.raises(DeviceNotConnectedError):
        state.run()
    assert len(state.frames) == 1
    assert len(state.sent) <= 16


def test_extra_freshness_polls_do_not_misalign_saved_observations_and_actions(monkeypatch):
    state = exercise(monkeypatch, timeout=0.05)
    state.run()
    observation_times = [frame["observation.state"][0].item() for frame in state.frames]
    frame_times = [instant for instant, _ in state.sent[::2]]
    assert observation_times == pytest.approx(frame_times)


@pytest.mark.parametrize("fps,control_hz", [(30, 0), (30, float("nan")), (60, 30)])
def test_invalid_rate_combinations_are_rejected(fps, control_hz):
    with pytest.raises(ValueError):
        load_loop().validate_record_rates(fps, control_hz)
