"""Exercises the bridge over real sockets with a from-scratch WebSocket client."""
import base64
import json
import os
import socket
import struct
import threading
import time
import unittest

from jetank.bridge import Bridge, map_message, origin_allowed, parse_command
from jetank.config import load_config
from jetank.gridmap import GridMap
from jetank.navigator import ARRIVED, FAILED, IDLE, Navigator
from jetank.runner import run_service
from jetank.sim import SimWorld, create_sim_robot

try:
    import websockets.sync.client as websockets_client
except ImportError:
    websockets_client = None

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config", "robot.json")


def small_grid():
    grid = GridMap(100, 100, 0.05)
    grid.fill_rect(0.0, 0.0, 4.99, 0.09)
    grid.fill_rect(0.0, 4.9, 4.99, 4.99)
    grid.fill_rect(0.0, 0.0, 0.09, 4.99)
    grid.fill_rect(4.9, 0.0, 4.99, 4.99)
    return grid


class Client(object):
    def __init__(self, address, headers=()):
        self.sock = socket.create_connection(address, timeout=5)
        self.buffer = b""
        lines = ["GET / HTTP/1.1", "Host: {}:{}".format(*address), "Upgrade: websocket",
                 "Connection: Upgrade", "Sec-WebSocket-Version: 13",
                 "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ=="] + list(headers)
        self.sock.sendall(("\r\n".join(lines) + "\r\n\r\n").encode())
        self.response = b""
        while b"\r\n\r\n" not in self.response:
            chunk = self.sock.recv(4096)
            if not chunk:
                break
            self.response += chunk
        head, _, self.buffer = self.response.partition(b"\r\n\r\n")
        self.head = head.decode()

    def _read(self, count):
        while len(self.buffer) < count:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("closed")
            self.buffer += chunk
        data, self.buffer = self.buffer[:count], self.buffer[count:]
        return data

    def recv_frame(self):
        first, second = self._read(2)
        size = second & 0x7F
        if size == 126:
            size = struct.unpack(">H", self._read(2))[0]
        elif size == 127:
            size = struct.unpack(">Q", self._read(8))[0]
        return first & 0x0F, self._read(size)

    def recv_json(self):
        while True:
            opcode, payload = self.recv_frame()
            if opcode == 1:
                return json.loads(payload.decode())

    def recv_type(self, kind):
        while True:
            message = self.recv_json()
            if message["type"] == kind:
                return message

    def send_raw(self, opcode, payload, fin=True, masked=True):
        mask = b"\x12\x34\x56\x78"
        size = len(payload)
        head = bytearray([(0x80 if fin else 0) | opcode])
        flag = 0x80 if masked else 0
        if size < 126:
            head.append(flag | size)
        elif size < 65536:
            head.append(flag | 126)
            head.extend(struct.pack(">H", size))
        else:
            head.append(flag | 127)
            head.extend(struct.pack(">Q", size))
        if masked:
            head.extend(mask)
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(bytes(head) + payload)

    def send_json(self, message):
        self.send_raw(1, json.dumps(message).encode())

    def close(self):
        self.sock.close()


def wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class PureFunctionsTest(unittest.TestCase):
    def test_map_message_runs_cover_exactly_the_occupied_cells(self):
        grid = GridMap(10, 4, 0.1, origin=(1.0, 2.0))
        for cx, cy in ((2, 1), (3, 1), (4, 1), (9, 3)):
            grid.cells[grid.index(cx, cy)] = 1
        message = map_message(grid)
        self.assertEqual(message["occupied_runs"], [[2, 1, 3], [9, 3, 1]])
        self.assertEqual(message["origin_xy_m"], [1.0, 2.0])
        json.dumps(message)

    def test_origin_rules(self):
        allowed = [(None, None), (None, "evil.example"),
                   ("http://127.0.0.1:8765", "127.0.0.1:8765"),
                   ("http://localhost:8765", "localhost:8765"),
                   ("127.0.0.1", "127.0.0.1:8765"),  # Non-browser client style.
                   ("http://192.168.0.7:8765", "192.168.0.7:8765")]
        refused = [("https://evil.example", "127.0.0.1:8765"),
                   ("null", "127.0.0.1:8765"),
                   ("http://evil.example", "evil.example:8765"),  # DNS rebinding.
                   ("http://127.0.0.1.evil.example", "127.0.0.1:8765")]
        for origin, host in allowed:
            self.assertTrue(origin_allowed(origin, host), (origin, host))
        for origin, host in refused:
            self.assertFalse(origin_allowed(origin, host), (origin, host))

    def test_parse_command(self):
        self.assertEqual(parse_command('{"type":"goal","x":1,"y":2.5}')[0],
                         {"type": "goal", "x": 1.0, "y": 2.5})
        self.assertEqual(parse_command('{"type":"cancel"}')[0], {"type": "cancel"})
        bad = ["not json", "[1]", '{"type":"goal","x":1}', '{"type":"nope"}',
               '{"type":"goal","x":"1","y":2}', '{"type":"goal","x":true,"y":2}',
               '{"type":"goal","x":NaN,"y":2}', '{"type":"goal","x":1e999,"y":2}']
        for text in bad:
            command, error = parse_command(text)
            self.assertIsNone(command, text)
            self.assertTrue(error, text)


class BridgeSocketTest(unittest.TestCase):
    def setUp(self):
        self.viewer = os.path.join(ROOT, "viewer", "index.html")
        self.bridge = Bridge("127.0.0.1", 0, map_message(small_grid()), self.viewer)
        self.bridge.start()
        self.address = self.bridge.address
        self.clients = []

    def tearDown(self):
        for client in self.clients:
            client.close()
        self.bridge.stop()

    def connect(self, headers=()):
        client = Client(self.address, headers)
        self.clients.append(client)
        return client

    def test_handshake_accept_value_matches_rfc6455_example(self):
        self.assertIn("101 Switching Protocols", self.connect().head)
        self.assertIn("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=", self.clients[0].head)

    def test_map_is_the_first_message(self):
        client = self.connect()
        self.bridge.publish_status({"type": "status"})
        self.assertEqual(client.recv_json()["type"], "map")

    def test_offered_subprotocol_is_confirmed(self):
        client = self.connect(["Sec-WebSocket-Protocol: ws, other"])
        self.assertIn("Sec-WebSocket-Protocol: ws\r\n", client.head + "\r\n")

    def test_foreign_origin_is_refused(self):
        client = self.connect(["Origin: https://evil.example"])
        self.assertIn("403", client.head)
        self.assertEqual(self.bridge.client_count(), 0)

    def test_commands_reach_the_queue_in_order(self):
        client = self.connect()
        client.send_json({"type": "goal", "x": 1.5, "y": 2})
        client.send_json({"type": "cancel"})
        got = []

        def collect():
            got.extend(self.bridge.poll_commands())
            return len(got) == 2

        self.assertTrue(wait_for(collect))
        self.assertEqual(got, [{"type": "goal", "x": 1.5, "y": 2.0}, {"type": "cancel"}])

    def test_bad_command_gets_an_error_only_for_that_client(self):
        bad, other = self.connect(), self.connect()
        bad.send_raw(1, b"not json")
        self.assertEqual(bad.recv_type("error")["message"], "invalid JSON")
        self.bridge.publish_status({"type": "status", "n": 1})
        self.assertEqual(other.recv_json()["type"], "map")
        self.assertEqual(other.recv_json()["type"], "status")
        self.assertEqual(self.bridge.poll_commands(), [])

    def test_fragmented_message_is_reassembled(self):
        client = self.connect()
        client.send_raw(1, b'{"type":', fin=False)
        client.send_raw(0, b'"can', fin=False)
        client.send_raw(0, b'cel"}')
        self.assertTrue(wait_for(lambda: self.bridge._commands))
        self.assertEqual(self.bridge.poll_commands(), [{"type": "cancel"}])

    def test_ping_is_answered_with_pong(self):
        client = self.connect()
        client.recv_json()
        client.send_raw(9, b"hi")
        self.assertEqual(client.recv_frame(), (10, b"hi"))

    def test_close_is_echoed_and_client_removed(self):
        client = self.connect()
        self.assertTrue(wait_for(lambda: self.bridge.client_count() == 1))
        client.send_raw(8, struct.pack(">H", 1000))
        self.assertTrue(wait_for(lambda: self.bridge.client_count() == 0))

    def test_unmasked_and_oversized_frames_drop_only_that_client(self):
        unmasked, huge, good = self.connect(), self.connect(), self.connect()
        self.assertTrue(wait_for(lambda: self.bridge.client_count() == 3))
        unmasked.send_raw(1, b'{"type":"cancel"}', masked=False)
        huge.send_raw(1, b"x" * (64 * 1024 + 1))
        self.assertTrue(wait_for(lambda: self.bridge.client_count() == 1))
        good.send_json({"type": "cancel"})
        self.assertTrue(wait_for(lambda: self.bridge._commands))
        self.assertEqual(self.bridge.poll_commands(), [{"type": "cancel"}])

    def test_publish_never_blocks_on_a_client_that_stops_reading(self):
        self.connect()
        self.assertTrue(wait_for(lambda: self.bridge.client_count() == 1))
        status = {"type": "status", "padding": "x" * 200000}
        longest = 0.0
        for _ in range(200):
            began = time.perf_counter()
            self.bridge.publish_status(status)
            longest = max(longest, time.perf_counter() - began)
        self.assertLess(longest, 0.1)

    def test_status_is_latest_wins_for_a_slow_client(self):
        client = self.connect()
        for number in range(500):
            self.bridge.publish_status({"type": "status", "n": number})
        wait_for(lambda: False, 0.2)
        seen = []
        self.assertEqual(client.recv_json()["type"], "map")
        while not seen or seen[-1] != 499:
            seen.append(client.recv_json()["n"])
        self.assertEqual(seen, sorted(seen))

    def test_http_serves_the_viewer_and_404s_the_rest(self):
        for path, expected in (("/", b"200 OK"), ("/secret", b"404")):
            sock = socket.create_connection(self.address, timeout=5)
            sock.sendall("GET {} HTTP/1.1\r\nHost: x\r\n\r\n".format(path).encode())
            data = b""
            while True:
                chunk = sock.recv(65536)
                if not chunk:
                    break
                data += chunk
            sock.close()
            self.assertIn(expected, data.split(b"\r\n")[0])
            if path == "/":
                self.assertIn(b"JETANK", data)

    def test_garbage_connection_does_not_kill_the_server(self):
        sock = socket.create_connection(self.address, timeout=5)
        sock.sendall(b"\x00\xff garbage\r\n\r\n")
        sock.close()
        self.assertEqual(self.connect().recv_json()["type"], "map")

    @unittest.skipIf(websockets_client is None, "websockets is not installed")
    def test_interoperates_with_the_websockets_library(self):
        url = "ws://{}:{}/".format(*self.address)
        with websockets_client.connect(url) as connection:
            self.assertEqual(json.loads(connection.recv())["type"], "map")
            self.bridge.publish_status({"type": "status", "state": "IDLE"})
            self.assertEqual(json.loads(connection.recv())["state"], "IDLE")
            connection.send(json.dumps({"type": "goal", "x": 1, "y": 2}))
            self.assertTrue(wait_for(lambda: self.bridge._commands))
        self.assertTrue(wait_for(lambda: self.bridge.client_count() == 0))


class EndToEndTest(unittest.TestCase):
    """A viewer drives the simulated robot through the whole stack."""

    def setUp(self):
        cfg = load_config(CONFIG)
        grid = small_grid()
        self.world = SimWorld(grid, cfg, (0.5, 2.5, 0.0), seed=3)
        self.robot = create_sim_robot(self.world, speed=50.0)
        self.nav = Navigator(cfg, grid, self.robot)
        self.bridge = Bridge("127.0.0.1", 0, map_message(grid))
        self.bridge.start()
        self.stopping = threading.Event()
        self.thread = threading.Thread(
            target=run_service,
            args=(self.robot, self.nav, self.bridge, "sim", 0.1, cfg.nav.goal_timeout_s),
            kwargs={"should_stop": self.stopping.is_set})
        self.thread.start()
        self.client = Client(self.bridge.address)

    def tearDown(self):
        self.client.close()
        self.stopping.set()
        self.thread.join()
        self.bridge.stop()

    def wait_state(self, state, limit=20.0):
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            status = self.client.recv_type("status")
            if status["state"] == state:
                return status
        self.fail("never reached {}".format(state))

    def test_goal_from_viewer_is_reached_and_status_is_serialisable(self):
        self.client.send_json({"type": "goal", "x": 2.0, "y": 2.5})
        status = self.wait_state(ARRIVED)
        self.assertEqual(status["source"], "sim")
        self.assertEqual(status["goal"], [2.0, 2.5])
        self.assertEqual(self.world.collisions, 0)

    def test_impossible_goal_is_reported_through_status(self):
        self.client.send_json({"type": "goal", "x": 0.02, "y": 2.5})
        self.assertEqual(self.wait_state(FAILED)["reason"], "goal_blocked")

    def test_cancel_stops_motors_and_clears_goal(self):
        self.client.send_json({"type": "goal", "x": 4.5, "y": 2.5})
        self.wait_state("DRIVE")
        self.client.send_json({"type": "cancel"})
        status = self.wait_state(IDLE)
        self.assertIsNone(status["goal"])
        self.assertEqual(self.world.command, (0.0, 0.0))

    def test_robot_keeps_going_after_the_viewer_disconnects(self):
        self.client.send_json({"type": "goal", "x": 2.0, "y": 2.5})
        self.wait_state("DRIVE")
        self.client.close()
        self.assertTrue(wait_for(lambda: self.nav.state == ARRIVED, 20.0))

    def test_motors_stop_when_the_service_loop_ends(self):
        self.client.send_json({"type": "goal", "x": 4.5, "y": 2.5})
        self.wait_state("DRIVE")
        self.stopping.set()
        self.thread.join()
        self.assertEqual(self.world.command, (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
