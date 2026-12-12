"""Synthetic host with the repository timestamped wire protocol. Contains no hardware imports.

Like the real host and its servos: an arm joint runs to its goal at no more than the action's speed cap
(`arm_goal_speed`, deg/s), and jumps to it when the action carries none.
"""

import json
import signal
import time
import cv2
import numpy as np
import zmq
from .freshness import stamp, unpack_command
from .core import finite, GOAL_SPEED_KEY, MAX_GOAL_SPEED, POSITION_KEYS, VELOCITY_KEYS


def main():
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    ctx = zmq.Context()
    command, observation = ctx.socket(zmq.PULL), ctx.socket(zmq.PUSH)
    command.setsockopt(zmq.CONFLATE, 1)
    observation.setsockopt(zmq.SNDHWM, 2)
    command.bind("tcp://127.0.0.1:5655")
    observation.bind("tcp://127.0.0.1:5656")
    state = dict(zip(POSITION_KEYS, [0.0, 0.0, 0.0, 0.0, 0.0, 50.0]))
    state.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
    goals, speed = dict(state), 0.0
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[:, :, 0] = 180
    rgb[:, :160, 1] = 100
    jpeg = cv2.imencode(".jpg", rgb)[1].tobytes()
    command_deadline = previous = time.monotonic()
    try:
        while not stopped:
            while command.poll(0):
                try:
                    packet = command.recv_json()
                    action, _ = unpack_command(packet, .5)
                    if not set(VELOCITY_KEYS) <= set(action) or set(action) - (set(POSITION_KEYS + VELOCITY_KEYS) | {GOAL_SPEED_KEY}):
                        raise ValueError("Invalid synthetic host action keys")
                    action = {key: finite(value) for key, value in action.items()}
                    if "arm_gripper.pos" in action and not 0 <= action["arm_gripper.pos"] <= 100:
                        raise ValueError("Invalid gripper target")
                    if not 0 <= action.get(GOAL_SPEED_KEY, 0.0) <= MAX_GOAL_SPEED:
                        raise ValueError("Invalid arm goal speed")
                except (ValueError, UnicodeError):
                    command_deadline = float("-inf")
                    state.update(dict.fromkeys(VELOCITY_KEYS, 0.0))
                    continue
                speed = action.get(GOAL_SPEED_KEY, 0.0)
                goals.update({k: v for k, v in action.items() if k in POSITION_KEYS})
                state.update({k: action[k] for k in VELOCITY_KEYS if k in action})
                command_deadline = packet["_lekiwi"]["expires_at"]
            if time.monotonic() > command_deadline:
                state.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
            now = time.monotonic()
            for key in POSITION_KEYS[:-1]:  # the cap is for the arm joints; the gripper jumps to its goal
                step = speed * (now - previous) if speed else float("inf")
                state[key] += max(-step, min(step, goals[key] - state[key]))
            state[POSITION_KEYS[-1]] = goals[POSITION_KEYS[-1]]
            previous = now
            try:
                observation.send_multipart(
                    [json.dumps(state | {"_cams": ["front", "wrist"], "_lekiwi": stamp()}).encode(), jpeg, jpeg], zmq.NOBLOCK
                )
            except zmq.Again:
                pass
            time.sleep(1.0 / 30.0)
    finally:
        command.close(0)
        observation.close(0)
        ctx.term()
