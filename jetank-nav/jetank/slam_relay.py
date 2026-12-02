"""Receives raw SLAM poses, converts them to the map frame, passes them to navigation.

Input, from tools/slam/mono_udp:
  {"t": 12.3, "p": [x, y, z], "f": [fx, fy, fz]}   SLAM-frame position and optical axis
  {"t": 12.3, "ok": false}                         tracking lost
Output, to UdpPoseSource:
  {"t": 12.3, "x": 1.0, "y": 2.0, "yaw": 0.5}
Lost frames are not forwarded. Navigation treats silence as "no fix".
"""
import json
import math
import socket


def convert_packet(packet, transform):
    """Return bytes to forward, or None to drop the packet."""
    try:
        message = json.loads(packet.decode("utf-8"))
        if message.get("ok", True) is False:
            return None
        position = [float(value) for value in message["p"]]
        forward = [float(value) for value in message["f"]]
        if len(position) != 3 or len(forward) != 3:
            return None
        stamp = float(message["t"])
        if not all(math.isfinite(value) for value in position + forward + [stamp]):
            return None
        pose = transform.apply(position, forward)
        return json.dumps({"t": stamp, "x": pose.x, "y": pose.y,
                           "yaw": pose.yaw}).encode("utf-8")
    except (ValueError, KeyError, TypeError, AttributeError):
        return None


def run_relay(transform, listen_port, target_host, target_port, should_stop=None, on_bound=None):
    """Forward until stopped. Return (forwarded, dropped)."""
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    forwarded = dropped = 0
    try:
        receiver.bind(("127.0.0.1", listen_port))
        receiver.settimeout(0.2)
        if on_bound is not None:
            on_bound(receiver.getsockname())
        while should_stop is None or not should_stop():
            try:
                packet = receiver.recv(2048)
            except socket.timeout:
                continue
            converted = convert_packet(packet, transform)
            if converted is None:
                dropped += 1
            else:
                sender.sendto(converted, (target_host, target_port))
                forwarded += 1
    finally:
        receiver.close()
        sender.close()
    return forwarded, dropped
