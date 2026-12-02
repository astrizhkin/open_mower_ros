#!/usr/bin/env python3
"""Send joystick frames to xbot_remote over its websocket, exactly as the app does.

Stdlib only - no `websockets`, no `paho`, no `pip`. This host and the dev images
have neither pip nor a websocket library, and a probe that needs an install is a
probe nobody runs.

The wire format is the contract this milestone must not change: a BSON document
with two doubles, `vx` and `vz`, on one binary websocket frame
(xbot_remote.cpp: `json::from_bson(msg->get_payload())`). It is encoded by hand
here so the probe cannot accidentally "fix" the protocol.

Usage:
    ws_send.py [--host H] [--port 9002] [--duration 4] [--hz 10] [--vx 0.3] [--vz 0.1]
"""
import argparse
import base64
import hashlib
import os
import socket
import struct
import sys
import time

OP_BINARY = 0x2
FIN = 0x80


def bson_two_doubles(pairs):
    """BSON: int32 length, elements, 0x00 terminator. Element type 0x01 = float64."""
    body = b""
    for key, value in pairs:
        body += b"\x01" + key.encode("utf-8") + b"\x00" + struct.pack("<d", value)
    doc = body + b"\x00"
    return struct.pack("<i", len(doc) + 4) + doc


def ws_connect(sock, host, port, path="/"):
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    req = (
        "GET %s HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (path, host, port, key)
    )
    sock.sendall(req.encode("ascii"))
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            raise RuntimeError("websocket handshake closed early")
        buf += chunk
    head, _ = buf.split(b"\r\n\r\n", 1)
    status = head.split(b"\r\n", 1)[0]
    if b"101" not in status:
        raise RuntimeError("websocket handshake failed: %s" % status.decode("latin1"))
    accept = base64.b64encode(
        hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode("ascii")).digest()
    ).decode("ascii")
    if accept.encode("ascii") not in head:
        raise RuntimeError("Sec-WebSocket-Accept mismatch")


def ws_send_binary(sock, payload):
    """Client frames must be masked (RFC 6455 5.3); websocketpp rejects otherwise."""
    mask = os.urandom(4)
    n = len(payload)
    if n < 126:
        header = struct.pack("!BB", FIN | OP_BINARY, 0x80 | n)
    elif n < 65536:
        header = struct.pack("!BBH", FIN | OP_BINARY, 0x80 | 126, n)
    else:
        header = struct.pack("!BBQ", FIN | OP_BINARY, 0x80 | 127, n)
    masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    sock.sendall(header + mask + masked)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9002)
    ap.add_argument("--duration", type=float, default=4.0)
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--vx", type=float, default=0.3)
    ap.add_argument("--vz", type=float, default=0.1)
    args = ap.parse_args()

    sock = socket.create_connection((args.host, args.port), timeout=10)
    ws_connect(sock, args.host, args.port)
    period = 1.0 / args.hz
    end = time.monotonic() + args.duration
    sent = 0
    try:
        while time.monotonic() < end:
            # A keep-alive frame first, once, because the real app sends them and the
            # node drops them (json.contains("ka")) - the probe should exercise that.
            if sent == 0:
                ws_send_binary(sock, bson_two_doubles([("ka", 1.0)]))
            ws_send_binary(sock, bson_two_doubles([("vx", args.vx), ("vz", args.vz)]))
            sent += 1
            time.sleep(period)
    except (OSError, socket.error) as e:
        # A half-finished send is not a passed send. Report what actually went out
        # and fail, so the harness cannot compare a sample count against a number
        # that was never reached.
        print("ws_send: FAILED after %d frames: %s" % (sent, e), file=sys.stderr)
        print("SENT_FRAMES=%d" % sent)
        return 1
    sock.close()
    print("ws_send: %d joystick frames (+1 keep-alive) to %s:%d, vx=%s vz=%s"
          % (sent, args.host, args.port, args.vx, args.vz))
    # Machine-readable: the harness feeds this straight into measure_twist.py as
    # --expect-samples, so "frames sent" and "samples received" are tied by an
    # assertion rather than by someone reading two lines of transcript.
    print("SENT_FRAMES=%d" % sent)
    return 0


if __name__ == "__main__":
    sys.exit(main())
