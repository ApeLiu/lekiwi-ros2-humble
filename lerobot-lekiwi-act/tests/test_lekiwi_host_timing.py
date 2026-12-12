"""Slow JPEG work cannot own the serial thread or queue stale state snapshots."""

import json
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

from lerobot.robots.lekiwi import lekiwi_host as module
from lerobot.robots.lekiwi.config_lekiwi import LeKiwiHostConfig
from lerobot.robots.lekiwi.freshness import stamp, command_packet


def test_host_config_has_independent_observation_rate():
    cfg = LeKiwiHostConfig(max_loop_freq_hz=60)
    assert getattr(cfg, "observation_hz", None) == 30.0


def test_latest_encoder_drops_pending_old_snapshots_and_never_reads_serial():
    entered, release = threading.Event(), threading.Event()
    captured, reads = [], []

    def encode(*args):
        captured.append(1)
        if len(captured) == 1:
            entered.set()
            assert release.wait(2)
        return True, b"jpeg"

    camera = SimpleNamespace(read_latest_with_timestamp=lambda: (reads.append(threading.get_ident()) or object(), time.monotonic()))
    # Removing the asynchronous latest-slot worker would make this test fail.
    factory = getattr(module, "ObservationEncoder", None)
    assert factory is not None, "Host needs a bounded asynchronous JPEG worker"
    with patch.object(module.cv2, "imencode", side_effect=encode):
        worker = factory({"wrist": camera}, 200)
        try:
            worker.submit({"position": 1, "_lekiwi": stamp()})
            assert entered.wait(2)
            worker.submit({"position": 2, "_lekiwi": stamp()})
            worker.submit({"position": 3, "_lekiwi": stamp()})
            release.set()
            result = None
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                frames = worker.take()
                if frames and json.loads(frames[0])["position"] == 3:
                    result = frames
                    break
                time.sleep(0.001)
            assert result and result[1:] == [b"jpeg"]
            assert len(captured) == 2
            assert all(tid != threading.get_ident() for tid in reads)
        finally:
            release.set()
            worker.close()
        assert not worker.thread.is_alive()


def test_serial_commands_and_gripper_feedback_continue_during_slow_encoding():
    entered, progressed, release = threading.Event(), threading.Event(), threading.Event()
    serial_threads, feedback_threads = [], []
    factory = getattr(module, "ObservationEncoder", None)
    run_loop = getattr(module, "run_host_loop", None)
    assert factory is not None and run_loop is not None, "Host must decouple image encoding from serial control"

    def encode(*args):
        entered.set()
        assert release.wait(2)
        return True, b"jpeg"

    class Robot:
        def send_action(self, data):
            serial_threads.append(threading.get_ident())
            if entered.is_set() and len(serial_threads) >= 5:
                progressed.set()
                release.set()
        def get_observation(self, *, include_cameras):
            assert not include_cameras
            feedback_threads.append(threading.get_ident())
            return {"position": len(feedback_threads)}
        def stop_motion(self):
            raise AssertionError("fresh commands must not trigger watchdog")

    socket = SimpleNamespace(recv_string=lambda flags: json.dumps(command_packet({})), send_multipart=lambda *a, **kw: None)
    host = SimpleNamespace(zmq_cmd_socket=socket, zmq_observation_socket=socket,
                           connection_time_s=0.08, max_loop_freq_hz=200,
                           watchdog_timeout_ms=500, observation_hz=30)
    with patch.object(module.cv2, "imencode", side_effect=encode):
        worker = factory({"wrist": SimpleNamespace(read_latest_with_timestamp=lambda: (object(), time.monotonic()))}, 200)
        try:
            run_loop(Robot(), host, worker)
            assert progressed.is_set(), "serial cycle stopped behind JPEG work"
            assert len(serial_threads) == len(feedback_threads) >= 5
            assert set(serial_threads + feedback_threads) == {threading.get_ident()}
        finally:
            release.set()
            worker.close()


def test_shutdown_stops_motion_before_waiting_for_encoder():
    import inspect
    events = []
    robot = SimpleNamespace(
        bus=SimpleNamespace(is_connected=True), is_connected=True, cameras={},
        connect=lambda **kw: None,
        stop_motion=lambda: events.append("stop"), disconnect=lambda: events.append("disconnect"),
    )
    host = SimpleNamespace(max_loop_freq_hz=60, disconnect=lambda: events.append("host"))
    worker = SimpleNamespace(close=lambda: events.append("encoder"))
    cfg = SimpleNamespace(robot=None, host=SimpleNamespace(observation_hz=30), allow_calibration_prompt=False)
    with patch.object(module, "LeKiwi", return_value=robot), patch.object(module, "LeKiwiHost", return_value=host), \
            patch.object(module, "ObservationEncoder", return_value=worker), \
            patch.object(module, "run_host_loop", side_effect=KeyboardInterrupt):
        inspect.unwrap(module.main)(cfg)
    assert events == ["stop", "encoder", "disconnect", "host"]


def test_shutdown_cleans_connected_bus_even_when_camera_connect_failed():
    import inspect
    events = []
    robot = SimpleNamespace(
        bus=SimpleNamespace(is_connected=True), is_connected=False,
        connect=lambda **kw: (_ for _ in ()).throw(RuntimeError("camera warmup failed")),
        stop_base=lambda: events.append("stop"), disconnect=lambda: events.append("disconnect"),
    )
    cfg = SimpleNamespace(robot=None, host=None, allow_calibration_prompt=False)
    import pytest
    with patch.object(module, "LeKiwi", return_value=robot), pytest.raises(RuntimeError, match="camera warmup"):
        inspect.unwrap(module.main)(cfg)
    assert events == ["stop", "disconnect"]


def test_robot_disconnect_closes_partial_connection_without_touching_unopened_camera():
    from lerobot.robots.lekiwi import LeKiwi
    robot = object.__new__(LeKiwi)
    robot.id = "synthetic"
    events = []
    robot.bus = SimpleNamespace(is_connected=True, disconnect=lambda disable: events.append("bus"))
    robot.cameras = {
        "front": SimpleNamespace(is_connected=True, disconnect=lambda: events.append("front")),
        "wrist": SimpleNamespace(is_connected=False, disconnect=lambda: events.append("unopened")),
    }
    robot.config = SimpleNamespace(disable_torque_on_disconnect=True)
    robot.stop_base = lambda: events.append("stop")
    robot.disconnect()
    assert events == ["stop", "bus", "front"]


def test_watchdog_reconfirms_idle_stop_at_bounded_cadence(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(module.time, "sleep", lambda duration: now.__setitem__(0, now[0] + duration))
    stops = []

    def receive(flags):
        raise module.zmq.Again()

    robot = SimpleNamespace(stop_motion=lambda: stops.append(now[0]), get_observation=lambda **kw: {})
    socket = SimpleNamespace(recv_string=receive)
    host = SimpleNamespace(zmq_cmd_socket=socket, connection_time_s=0.85,
                           max_loop_freq_hz=60, watchdog_timeout_ms=50)
    encoder = SimpleNamespace(submit=lambda state: None, take=lambda: None)
    module.run_host_loop(robot, host, encoder)
    assert len(stops) >= 3
    assert all(0.24 <= later - earlier <= 0.28 for earlier, later in zip(stops, stops[1:]))


def test_failed_watchdog_stop_blocks_motion_until_retry_is_confirmed(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(module.time, "sleep", lambda duration: now.__setitem__(0, now[0] + duration))
    stops, commands = [], []
    scheduled = [0.1, 0.4, 0.65]

    def receive(flags):
        if scheduled and now[0] >= scheduled[0]:
            scheduled.pop(0)
            return json.dumps(command_packet({"x.vel": 0.1}))
        raise module.zmq.Again()

    def stop():
        stops.append(now[0])
        if len(stops) <= 2:
            raise RuntimeError("stop readback failed")

    robot = SimpleNamespace(stop_motion=stop, get_observation=lambda **kw: {},
                            send_action=lambda data: commands.append(now[0]))
    host = SimpleNamespace(zmq_cmd_socket=SimpleNamespace(recv_string=receive), connection_time_s=0.85,
                           max_loop_freq_hz=60, watchdog_timeout_ms=50)
    encoder = SimpleNamespace(submit=lambda state: None, take=lambda: None)
    module.run_host_loop(robot, host, encoder)
    assert len(stops) >= 3
    assert len(commands) == 1 and commands[0] >= 0.65


def test_shutdown_failed_stop_releases_wheels_before_slow_cleanup():
    import inspect
    events = []

    def fail_stop():
        events.append("stop")
        raise RuntimeError("unconfirmed wheel")

    robot = SimpleNamespace(
        bus=SimpleNamespace(is_connected=True, disable_torque=lambda motors, **kw: events.append("torque_off")),
        base_motors=["base_left_wheel"], cameras={}, connect=lambda **kw: None,
        stop_motion=fail_stop, disconnect=lambda: events.append("disconnect"),
    )
    host = SimpleNamespace(max_loop_freq_hz=60, disconnect=lambda: events.append("host"))
    worker = SimpleNamespace(close=lambda: events.append("encoder"))
    cfg = SimpleNamespace(robot=None, host=SimpleNamespace(observation_hz=30), allow_calibration_prompt=False)
    with patch.object(module, "LeKiwi", return_value=robot), patch.object(module, "LeKiwiHost", return_value=host), \
            patch.object(module, "ObservationEncoder", return_value=worker), \
            patch.object(module, "run_host_loop", side_effect=KeyboardInterrupt):
        inspect.unwrap(module.main)(cfg)
    assert events == ["stop", "torque_off", "encoder", "disconnect", "host"]
