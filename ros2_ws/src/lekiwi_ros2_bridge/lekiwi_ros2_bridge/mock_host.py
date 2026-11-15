"""Synthetic host with the exact upstream wire protocol. Contains no hardware imports."""

import json
import signal
import time
import cv2
import numpy as np
import zmq
from .core import POSITION_KEYS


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
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[:, :, 0] = 180
    rgb[:, :160, 1] = 100
    jpeg = cv2.imencode(".jpg", rgb)[1].tobytes()
    last_command = time.monotonic()
    try:
        while not stopped:
            while command.poll(0):
                state.update(command.recv_json())
                last_command = time.monotonic()
            if time.monotonic() - last_command > 0.5:
                state.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
            try:
                observation.send_multipart(
                    [json.dumps(state | {"_cams": ["front", "wrist"]}).encode(), jpeg, jpeg], zmq.NOBLOCK
                )
            except zmq.Again:
                pass
            time.sleep(1.0 / 30.0)
    finally:
        command.close(0)
        observation.close(0)
        ctx.term()
