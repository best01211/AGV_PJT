"""WebSocket server that connects viewers (UE, web) to the navigator.

See docs/protocol.md. Standard library only, Python 3.6 compatible.

The control loop must never wait on a viewer. So publish_status() only stores
data, per-client writer threads do all the sending, and a slow client just misses
intermediate status messages.
"""
import base64
import hashlib
import json
import math
import os
import re
import socket
import struct
import threading
from collections import deque

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
_MAX_MESSAGE_BYTES = 64 * 1024
_MAX_HEADER_BYTES = 16 * 1024
_SOCKET_TIMEOUT_S = 2.0
_TEXT, _BINARY, _CLOSE, _PING, _PONG, _CONTINUATION = 0x1, 0x2, 0x8, 0x9, 0xA, 0x0
_IPV4 = re.compile(r"^\d{1,3}(\.\d{1,3}){3}$")


class _ProtocolError(Exception):
    pass


def map_message(grid):
    """Encode the static map as horizontal runs of occupied cells."""
    runs = []
    for cy in range(grid.height):
        cx = 0
        while cx < grid.width:
            if grid.cells[grid.index(cx, cy)]:
                start = cx
                while cx < grid.width and grid.cells[grid.index(cx, cy)]:
                    cx += 1
                runs.append([start, cy, cx - start])
            else:
                cx += 1
    return {"type": "map", "resolution_m": grid.resolution,
            "origin_xy_m": list(grid.origin), "width": grid.width,
            "height": grid.height, "occupied_runs": runs}


def _hostname(value):
    """'http://Host:80' or 'host:80' -> 'host'. Also unwraps [ipv6]."""
    if "://" in value:
        value = value.split("://", 1)[1]
    value = value.split("/", 1)[0].lower()
    if value.startswith("["):
        return value[1:].split("]", 1)[0]
    return value.split(":", 1)[0]


def origin_allowed(origin, host):
    """Stop web pages on other sites from commanding a robot via the browser.

    Non-browser clients send no Origin. Requiring Host to be an IP or localhost
    also blocks DNS rebinding, where an attacker's name resolves to this machine.
    """
    if origin is None:
        return True
    hostname = _hostname(host or "")
    if hostname != "localhost" and not _IPV4.match(hostname):
        return False
    return _hostname(origin) == hostname


def _encode_frame(opcode, payload):
    header = bytearray([0x80 | opcode])
    size = len(payload)
    if size < 126:
        header.append(size)
    elif size < 65536:
        header.append(126)
        header.extend(struct.pack(">H", size))
    else:
        header.append(127)
        header.extend(struct.pack(">Q", size))
    return bytes(header) + payload


def _read_exact(sock, count):
    data = bytearray()
    while len(data) < count:
        chunk = sock.recv(count - len(data))
        if not chunk:
            raise ConnectionError("peer closed")
        data.extend(chunk)
    return bytes(data)


def _read_frame(sock):
    first, second = _read_exact(sock, 2)
    fin, opcode = bool(first & 0x80), first & 0x0F
    if first & 0x70:
        raise _ProtocolError("reserved bits set")
    if not second & 0x80:
        raise _ProtocolError("client frames must be masked")
    size = second & 0x7F
    if size == 126:
        size = struct.unpack(">H", _read_exact(sock, 2))[0]
    elif size == 127:
        size = struct.unpack(">Q", _read_exact(sock, 8))[0]
    if size > _MAX_MESSAGE_BYTES:
        raise _ProtocolError("message too large")
    if opcode >= 0x8 and (size > 125 or not fin):
        raise _ProtocolError("bad control frame")
    mask = _read_exact(sock, 4)
    masked = _read_exact(sock, size)
    return fin, opcode, bytes(b ^ mask[i % 4] for i, b in enumerate(masked))


def parse_command(text):
    """Return (command, None) for a valid command, or (None, error message)."""
    try:
        message = json.loads(text)
    except ValueError:
        return None, "invalid JSON"
    if not isinstance(message, dict):
        return None, "message must be a JSON object"
    kind = message.get("type")
    if kind == "cancel":
        return {"type": "cancel"}, None
    if kind == "goal":
        x, y = message.get("x"), message.get("y")
        for value in (x, y):
            is_number = isinstance(value, (int, float)) and not isinstance(value, bool)
            if not is_number or not math.isfinite(value):
                return None, "goal needs numeric x and y"
        return {"type": "goal", "x": float(x), "y": float(y)}, None
    if kind == "speed":
        value = message.get("value")
        is_number = isinstance(value, (int, float)) and not isinstance(value, bool)
        if not is_number or not math.isfinite(value) or not 0.1 <= value <= 50:
            return None, "speed needs a number between 0.1 and 50"
        return {"type": "speed", "value": float(value)}, None
    return None, "unknown message type: {}".format(kind)


class _Client(object):
    def __init__(self, sock, first_message):
        self.sock = sock
        self._ready = threading.Condition()
        self._frames = deque([first_message])  # Control and error frames, in order.
        self._status = None  # Newest only: older status messages are never queued.
        self._closed = False

    def enqueue(self, frame):
        with self._ready:
            self._frames.append(frame)
            self._ready.notify()

    def set_status(self, frame):
        with self._ready:
            self._status = frame
            self._ready.notify()

    def close(self):
        with self._ready:
            self._closed = True
            self._ready.notify()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass

    def writer(self):
        try:
            while True:
                with self._ready:
                    while not (self._frames or self._status or self._closed):
                        self._ready.wait()
                    if self._closed:
                        return
                    if self._frames:
                        frame = self._frames.popleft()
                    else:
                        frame, self._status = self._status, None
                self.sock.sendall(frame)
        except OSError:
            self.close()


class Bridge(object):
    def __init__(self, host, port, map_msg, viewer_path=None):
        self._host, self._port = host, port
        self._map_frame = _encode_frame(_TEXT, json.dumps(map_msg).encode("utf-8"))
        self._viewer_path = viewer_path
        self._commands = deque()
        self._clients = []
        self._lock = threading.Lock()
        self._listener = None
        self._stopping = threading.Event()

    @property
    def address(self):
        return self._listener.getsockname()

    def start(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((self._host, self._port))
        listener.listen(8)
        self._listener = listener
        self._spawn(self._accept_loop)

    def stop(self):
        self._stopping.set()
        if self._listener is not None:
            self._listener.close()
        with self._lock:
            clients = list(self._clients)
        for client in clients:
            client.close()

    def client_count(self):
        with self._lock:
            return len(self._clients)

    def poll_commands(self):
        """Commands received since the last call. Called from the control loop."""
        commands = []
        while self._commands:
            commands.append(self._commands.popleft())
        return commands

    def publish_status(self, status):
        """Never blocks on the network; called from the control loop."""
        with self._lock:
            clients = list(self._clients)
        if not clients:
            return
        frame = _encode_frame(_TEXT, json.dumps(status).encode("utf-8"))
        for client in clients:
            client.set_status(frame)

    @staticmethod
    def _spawn(target, *args):
        thread = threading.Thread(target=target, args=args)
        thread.daemon = True
        thread.start()

    def _accept_loop(self):
        while not self._stopping.is_set():
            try:
                sock, _ = self._listener.accept()
            except OSError:
                return
            self._spawn(self._serve, sock)

    def _serve(self, sock):
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(_SOCKET_TIMEOUT_S)
            request_line, headers = self._read_request(sock)
            if headers.get("upgrade", "").lower() == "websocket":
                self._serve_websocket(sock, headers)
            else:
                self._serve_http(sock, request_line)
        except (OSError, ValueError, _ProtocolError):
            pass
        finally:
            sock.close()

    @staticmethod
    def _read_request(sock):
        data = bytearray()
        while b"\r\n\r\n" not in data:
            chunk = sock.recv(4096)
            if not chunk:
                raise ConnectionError("peer closed during handshake")
            data.extend(chunk)
            if len(data) > _MAX_HEADER_BYTES:
                raise _ProtocolError("request header too large")
        lines = bytes(data).split(b"\r\n\r\n", 1)[0].decode("latin-1").split("\r\n")
        headers = {}
        for line in lines[1:]:
            name, _, value = line.partition(":")
            headers[name.strip().lower()] = value.strip()
        return lines[0], headers

    def _serve_http(self, sock, request_line):
        parts = request_line.split(" ")
        path = parts[1] if len(parts) > 1 else ""
        if path == "/" and self._viewer_path and os.path.isfile(self._viewer_path):
            with open(self._viewer_path, "rb") as handle:
                body = handle.read()
            self._respond(sock, "200 OK", body, "text/html; charset=utf-8")
        else:
            self._respond(sock, "404 Not Found", b"not found\n", "text/plain")

    @staticmethod
    def _respond(sock, status, body, content_type):
        head = "HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n"
        sock.sendall(head.format(status, content_type, len(body)).encode("latin-1") + body)

    def _serve_websocket(self, sock, headers):
        key = headers.get("sec-websocket-key")
        if not key:
            self._respond(sock, "400 Bad Request", b"missing key\n", "text/plain")
            return
        if not origin_allowed(headers.get("origin"), headers.get("host")):
            self._respond(sock, "403 Forbidden", b"origin not allowed\n", "text/plain")
            return
        accept = base64.b64encode(
            hashlib.sha1((key + _WS_GUID).encode("ascii")).digest()).decode("ascii")
        reply = ["HTTP/1.1 101 Switching Protocols", "Upgrade: websocket",
                 "Connection: Upgrade", "Sec-WebSocket-Accept: " + accept]
        offered = headers.get("sec-websocket-protocol")
        if offered:
            # Some clients (UE's libwebsockets backend) always offer one and may
            # drop the connection unless it is confirmed. The protocol has no variants.
            reply.append("Sec-WebSocket-Protocol: " + offered.split(",")[0].strip())
        sock.sendall(("\r\n".join(reply) + "\r\n\r\n").encode("latin-1"))

        client = _Client(sock, self._map_frame)
        with self._lock:
            self._clients.append(client)
        self._spawn(client.writer)
        try:
            sock.settimeout(None)  # Writer sends may overlap; see _Client.writer.
            self._read_loop(sock, client)
        finally:
            with self._lock:
                self._clients.remove(client)
            client.close()

    def _read_loop(self, sock, client):
        fragments = bytearray()
        in_message = False
        while not self._stopping.is_set():
            fin, opcode, payload = _read_frame(sock)
            if opcode == _CLOSE:
                client.enqueue(_encode_frame(_CLOSE, payload[:2]))
                return
            if opcode == _PING:
                client.enqueue(_encode_frame(_PONG, payload))
            elif opcode in (_TEXT, _CONTINUATION):
                if (opcode == _TEXT) == in_message:
                    raise _ProtocolError("bad fragmentation")
                fragments.extend(payload)
                if len(fragments) > _MAX_MESSAGE_BYTES:
                    raise _ProtocolError("message too large")
                in_message = not fin
                if fin:
                    self._handle_text(bytes(fragments), client)
                    del fragments[:]
            elif opcode != _PONG:
                raise _ProtocolError("unsupported opcode")

    def _handle_text(self, data, client):
        try:
            command, error = parse_command(data.decode("utf-8"))
        except UnicodeDecodeError:
            command, error = None, "invalid UTF-8"
        if command is not None:
            self._commands.append(command)
        else:
            reply = json.dumps({"type": "error", "message": error}).encode("utf-8")
            client.enqueue(_encode_frame(_TEXT, reply))
