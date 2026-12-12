"""Client transport lifecycle without opening a socket."""

from types import SimpleNamespace

import pytest

from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
from lerobot.utils.errors import DeviceNotConnectedError


@pytest.mark.parametrize("available", [False, True])
def test_client_closes_without_linger_including_failed_connection(available):
    sockets = []

    class Socket:
        def __init__(self):
            self.options, self.closed = {}, None

        def connect(self, address):
            pass

        def setsockopt(self, key, value):
            self.options[key] = value

        def close(self, linger=None):
            self.closed = linger

    class Context:
        terminated = False

        def socket(self, kind):
            socket = Socket()
            sockets.append(socket)
            return socket

        def term(self):
            assert all(socket.closed == 0 for socket in sockets)
            self.terminated = True

    class Poller:
        def register(self, socket, event):
            self.socket, self.event = socket, event

        def poll(self, timeout):
            return [(self.socket, self.event)] if available else []

    context = Context()
    robot = LeKiwiClient(LeKiwiClientConfig(remote_ip="127.0.0.1", cameras={}))
    robot._zmq = SimpleNamespace(Context=lambda: context, Poller=Poller,
                                PUSH=1, PULL=2, CONFLATE=3, RCVHWM=4, POLLIN=5, LINGER=6)
    if available:
        robot.connect()
        assert all(socket.options.get(6) == 0 for socket in sockets)
        robot.disconnect()
    else:
        with pytest.raises(DeviceNotConnectedError):
            robot.connect()
    assert context.terminated
    assert all(socket.closed == 0 for socket in sockets)
    assert not robot.is_connected
    assert robot.zmq_context is None
