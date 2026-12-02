#!/usr/bin/env python3
"""The MQTT 3.1.1 client used by the M0.1 contract fixture.

THIS IS NOT A SECOND MQTT IMPLEMENTATION. It is botctrl's protocol layer, extracted
by line range (not retyped) from tools/botctrl/botctrl.py on branch
task/T1.1-mqtt-tooling @ 84085c4a783367771458bd1e580d9488121d84b6:
  lines 33-78   constants, MqttError, StdoutClosed
  lines 81-184  packet encoding
  lines 187-242 packet decoding, Message
  lines 245-281 topic construction (prefix rules mirroring xbot_monitoring)
  lines 402-549 MqttClient over a plain socket
botctrl itself now lives in striga_cli (ros/botctrl.py) and there is no copy of it on
this branch, so the fixture carries the extraction rather than re-deriving a codec.
selftest/test_codec.py compares this file against botctrl.py functionally when
BOTCTRL_PY points at a botctrl.py, and says loudly when it cannot.

One addition, marked where it is used: publish_qos(). botctrl never needs the wire QoS
(it publishes at QoS 0 and subscribes at QoS 0); the contract fixture does, because
QoS is part of what is pinned.

Stdlib only, same constraint as botctrl: no paho, no pip, runs in the pip-less
dev containers (Python 3.8+).
"""

import argparse
import json
from collections import namedtuple
import math
import os
import select
import socket
import struct
import sys
import time

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 1883
DEFAULT_KEEPALIVE = 30
DEFAULT_DURATION = 10.0
DEFAULT_WAIT_TIMEOUT = 120.0

# Topic names as produced/consumed by xbot_monitoring.
ACTION_TOPIC = "actionJson"          # inbound: xbot_monitoring.cpp:278,298
STATE_TOPIC = "robot_state"          # outbound: xbot_monitoring.cpp:590
STATE_JSON_TOPIC = STATE_TOPIC + "/json"
STATE_BSON_TOPIC = STATE_TOPIC + "/bson"

# The high-level state name reported while the mower is idle. Read from the code,
# not guessed: IdleBehavior::state_name() returns "IDLE" (IdleBehavior.cpp:40-42),
# and it reaches the payload as RobotState.current_state via
# monitoring.cpp:129 (state.current_state = msg->state_name) and
# xbot_monitoring.cpp:572 (j["current_state"] = msg->current_state).
IDLE_STATE = "IDLE"

# Action id is namespaced: mower_logic:idle/start_mowing
# (IdleBehavior.cpp:205 handles "start_mowing" under the "mower_logic:idle" node).
START_MOWING_ACTION = "mower_logic:idle/start_mowing"

MAX_FALLBACK_CHARS = 120

CONNACK_REASONS = {
    0: "accepted",
    1: "unacceptable protocol version",
    2: "identifier rejected",
    3: "server unavailable",
    4: "bad user name or password",
    5: "not authorized",
}


class MqttError(Exception):
    """Protocol or transport failure."""


class StdoutClosed(Exception):
    """Our own output stream was closed (piped into head/less).

    Kept separate from BrokenPipeError on purpose: BrokenPipeError is also what a
    dead broker socket raises, and the two must not be confused - one is a normal
    end of a pipe, the other is a truncated log that must exit non-zero.
    """
# --------------------------------------------------------------------------
# packet encoding (pure functions, unit-tested without a socket)
# --------------------------------------------------------------------------

def encode_remaining_length(value):
    """MQTT variable-byte integer, 1-4 bytes."""
    if value < 0 or value > 268435455:
        raise ValueError("remaining length out of range: %d" % value)
    out = bytearray()
    while True:
        byte = value % 128
        value //= 128
        if value:
            byte |= 0x80
        out.append(byte)
        if not value:
            break
    return bytes(out)


def decode_remaining_length(data, offset=0):
    """Return (value, next_offset). Raises MqttError when truncated/malformed."""
    multiplier = 1
    value = 0
    idx = offset
    while True:
        if idx >= len(data):
            raise MqttError("truncated remaining length field")
        byte = data[idx]
        idx += 1
        value += (byte & 0x7F) * multiplier
        if multiplier > 128 * 128 * 128:
            raise MqttError("malformed remaining length field")
        multiplier *= 128
        if not byte & 0x80:
            break
    return value, idx


def encode_string(text):
    raw = text.encode("utf-8")
    return struct.pack("!H", len(raw)) + raw


def _packet(header_byte, body):
    return bytes([header_byte]) + encode_remaining_length(len(body)) + body


def encode_connect(client_id, keepalive=DEFAULT_KEEPALIVE, username=None, password=None):
    flags = 0x02  # clean session
    if username is not None:
        flags |= 0x80
    if password is not None:
        flags |= 0x40
    body = b"\x00\x04MQTT" + bytes([4, flags]) + struct.pack("!H", keepalive)
    body += encode_string(client_id)
    if username is not None:
        body += encode_string(username)
    if password is not None:
        body += encode_string(password)
    return _packet(0x10, body)


def encode_subscribe(topics, packet_id, qos=0):
    """topics: list of filters. One SUBSCRIBE packet, one packet id."""
    body = struct.pack("!H", packet_id)
    for topic in topics:
        body += encode_string(topic) + bytes([qos])
    return _packet(0x82, body)  # type 8, flags 0b0010 are mandatory for SUBSCRIBE


def encode_publish(topic, payload, qos=0, retain=False, packet_id=None):
    if isinstance(payload, str):
        payload = payload.encode("utf-8")
    flags = (qos & 0x03) << 1
    if retain:
        flags |= 0x01
    body = encode_string(topic)
    if qos > 0:
        if packet_id is None:
            raise ValueError("QoS > 0 needs a packet id")
        body += struct.pack("!H", packet_id)
    body += payload
    return _packet(0x30 | flags, body)


def encode_pingreq():
    return b"\xC0\x00"


def encode_disconnect():
    return b"\xE0\x00"


def encode_action_payload(action_id, parameters=None):
    """The actionJson envelope xbot_monitoring parses at :298-345.

    'parameters' is forwarded as ActionData.parameters, which is a plain string
    (xbot_msgs/ActionData.msg), so it is sent as a JSON string, not an object.
    """
    envelope = {"action": action_id}
    if parameters is not None:
        envelope["parameters"] = parameters
    return json.dumps(envelope, separators=(",", ":"))
# --------------------------------------------------------------------------
# packet decoding
# --------------------------------------------------------------------------

class Packet(object):
    __slots__ = ("ptype", "flags", "body")

    def __init__(self, ptype, flags, body):
        self.ptype = ptype
        self.flags = flags
        self.body = body

    def __repr__(self):
        return "Packet(type=%d, flags=%d, body=%r)" % (self.ptype, self.flags, self.body)


def parse_packet(data):
    """Return (Packet|None, bytes_consumed). (None, 0) means 'need more bytes'."""
    if not data:
        return None, 0
    try:
        length, header_size = decode_remaining_length(data, 1)
    except MqttError:
        return None, 0
    total = header_size + length
    if len(data) < total:
        return None, 0
    return Packet(data[0] >> 4, data[0] & 0x0F, bytes(data[header_size:total])), total


def parse_publish(packet):
    """Return (topic, payload_bytes, packet_id|None, retain) for a PUBLISH packet.

    The retain bit is part of the message, not metadata: the product retains
    actions/version/sensor_infos/map (xbot_monitoring.cpp:336,418,504,619,625), and a
    retained snapshot is a leftover from an earlier session, not a live event.
    """
    qos = (packet.flags >> 1) & 0x03
    body = packet.body
    if len(body) < 2:
        raise MqttError("PUBLISH packet too short")
    topic_len = struct.unpack("!H", body[:2])[0]
    if len(body) < 2 + topic_len:
        raise MqttError("PUBLISH topic truncated")
    topic = body[2:2 + topic_len].decode("utf-8", "replace")
    idx = 2 + topic_len
    packet_id = None
    if qos > 0:
        if len(body) < idx + 2:
            raise MqttError("PUBLISH packet id truncated")
        packet_id = struct.unpack("!H", body[idx:idx + 2])[0]
        idx += 2
    return topic, body[idx:], packet_id, bool(packet.flags & 0x01)


Message = namedtuple("Message", "topic payload retain")
# --------------------------------------------------------------------------
# topic construction
# --------------------------------------------------------------------------

def normalize_prefix(prefix):
    """Mirror xbot_monitoring.cpp:819-822: a non-empty prefix ends with '/'."""
    if not prefix:
        return ""
    if not prefix.endswith("/"):
        return prefix + "/"
    return prefix


def topic_for(prefix, name):
    return normalize_prefix(prefix) + name


def action_topic(prefix=""):
    return topic_for(prefix, ACTION_TOPIC)


def state_topics(prefix=""):
    """What the IDLE wait listens on. */bson is not decoded - out of scope for T1."""
    return [topic_for(prefix, STATE_JSON_TOPIC), topic_for(prefix, STATE_TOPIC)]


def short_topic(topic, prefix=""):
    """Prefix stripped (and the /json|/bson encoding suffix dropped) for the log."""
    norm = normalize_prefix(prefix)
    name = topic
    if norm and name.startswith(norm):
        name = name[len(norm):]
    for encoding in ("/json", "/bson"):
        if name.endswith(encoding):
            name = name[: -len(encoding)]
            break
    return name


def publish_qos(packet):
    """Wire QoS of a PUBLISH packet. The one field botctrl does not surface.

    Caveat that belongs in any report of a QoS reading: delivery QoS is
    min(publisher QoS, subscriber QoS). A subscriber at QoS 1 cannot tell a producer
    at QoS 1 from one at QoS 2. The fixture subscribes at QoS 1 and says so.
    """
    return (packet.flags >> 1) & 0x03


def publish_with_qos(client, topic, payload, qos=0, retain=False):
    """Third marked addition, and the reason it exists is a limit in botctrl: its
    publish() calls encode_publish(...) with no packet id, so it can only send QoS 0.
    The negative-control publisher has to send the retained families at their pinned
    QoS 1, or the checker's QoS comparison would be testing nothing.

    QoS 1 here waits for the PUBACK, because a QoS 1 publish that is never acknowledged
    is retransmitted by the broker and inflates the message counts the checker reports.
    QoS 2 is not implemented: the producer never publishes at 2 (client_->publish at
    :97/:111 uses 1, and the default 0 elsewhere), and asking for it here raises rather
    than silently downgrading.
    """
    if qos == 0:
        client.publish(topic, payload, qos=0, retain=retain)
        return
    if qos != 1:
        raise ValueError("this fixture publishes at QoS 0 or 1 only; got %d" % qos)
    packet_id = client._packet_id()
    client._send(encode_publish(topic, payload, qos, retain, packet_id=packet_id))
    ack = client._await(4, time.monotonic() + client.timeout)  # PUBACK
    if len(ack.body) < 2:
        raise MqttError("malformed PUBACK")


def messages_with_qos(client, deadline=None):
    """Second marked addition to the extraction, for the same reason as publish_qos:
    the contract pins QoS, and botctrl's messages() throws it away.

    Same shape as botctrl's generator - keep-alive sliced at half the interval so a
    long listen is not dropped by the broker - but yields (topic, payload, qos, retain).
    """
    while True:
        if deadline is not None and time.monotonic() >= deadline:
            return
        slice_deadline = deadline
        if client.keepalive:
            next_ping = client._last_tx + client.keepalive / 2.0
            if slice_deadline is None or next_ping < slice_deadline:
                slice_deadline = next_ping
        packet = client._read_packet(slice_deadline)
        if packet is None:
            if deadline is not None and time.monotonic() >= deadline:
                return
            if packet is None and client.keepalive:
                client.ping()
            continue
        if packet.ptype == 3:
            topic, payload, _packet_id, retain = parse_publish(packet)
            yield topic, payload, publish_qos(packet), retain
        elif packet.ptype == 14:
            return
# --------------------------------------------------------------------------
# MQTT client over a plain socket
# --------------------------------------------------------------------------

class MqttClient(object):
    def __init__(self, host, port, client_id="botctrl", keepalive=DEFAULT_KEEPALIVE,
                 timeout=10.0, username=None, password=None):
        self.host = host
        self.port = int(port)
        self.client_id = client_id
        self.keepalive = keepalive
        self.timeout = timeout
        self.username = username
        self.password = password
        self._sock = None
        self._rx = bytearray()
        self._next_packet_id = 1
        self._last_tx = 0.0

    # -- transport ---------------------------------------------------------
    def _send(self, data):
        try:
            self._sock.sendall(data)
        except OSError as exc:
            # BrokenPipeError lands here when the broker has already dropped us.
            # Name it as a broker failure, never as a closed stdout.
            raise MqttError("write to broker failed: %s" % exc)
        self._last_tx = time.monotonic()

    def _packet_id(self):
        pid = self._next_packet_id
        self._next_packet_id = self._next_packet_id % 65535 + 1
        return pid

    def _read_packet(self, deadline=None):
        while True:
            packet, consumed = parse_packet(self._rx)
            if packet is not None:
                del self._rx[:consumed]
                return packet
            remaining = None
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
            ready, _, _ = select.select([self._sock], [], [], remaining)
            if not ready:
                return None
            chunk = self._sock.recv(65536)
            if not chunk:
                raise MqttError("broker closed the connection")
            self._rx += chunk

    def _await(self, ptype, deadline):
        while True:
            packet = self._read_packet(deadline)
            if packet is None:
                raise MqttError("timed out waiting for packet type %d" % ptype)
            if packet.ptype == ptype:
                return packet

    # -- protocol ----------------------------------------------------------
    def connect(self):
        self._sock = socket.create_connection((self.host, self.port), self.timeout)
        self._last_tx = time.monotonic()
        self._send(encode_connect(self.client_id, self.keepalive,
                                  self.username, self.password))
        deadline = time.monotonic() + self.timeout
        connack = self._await(2, deadline)
        if len(connack.body) < 2:
            raise MqttError("malformed CONNACK")
        reason = connack.body[1]
        if reason != 0:
            raise MqttError("CONNACK refused: %s (%d)" %
                            (CONNACK_REASONS.get(reason, "unknown"), reason))

    def subscribe(self, topics, qos=0):
        topics = list(topics)
        self._send(encode_subscribe(topics, self._packet_id(), qos))
        deadline = time.monotonic() + self.timeout
        suback = self._await(9, deadline)
        if len(suback.body) < 3:
            raise MqttError("malformed SUBACK")
        # One return code per filter, in order, after the 2-byte packet id. Checking
        # only the last one hides a refused first filter until the wait times out.
        granted = suback.body[2:]
        if len(granted) != len(topics):
            raise MqttError("SUBACK returned %d return codes for %d filters"
                            % (len(granted), len(topics)))
        for topic, code in zip(topics, granted):
            if code == 0x80:
                raise MqttError("SUBACK refused the subscription to %s" % topic)
        return granted[-1]

    def publish(self, topic, payload, qos=0, retain=False):
        self._send(encode_publish(topic, payload, qos, retain))

    def ping(self):
        self._send(encode_pingreq())

    def disconnect(self):
        if self._sock is None:
            return
        try:
            self._send(encode_disconnect())
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass
        self._sock = None

    def messages(self, deadline=None, keepalive_ping=True):
        """Yield (topic, payload_bytes) for every PUBLISH until the deadline.

        The read is sliced to half the keep-alive so a PINGREQ goes out while the
        line is idle: without it a broker drops the client after ~1.5x keep-alive
        and a 600 s `status` run dies silently halfway through.
        """
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                return
            slice_deadline = deadline
            if keepalive_ping and self.keepalive:
                next_ping = self._last_tx + self.keepalive / 2.0
                if slice_deadline is None or next_ping < slice_deadline:
                    slice_deadline = next_ping
            packet = self._read_packet(slice_deadline)
            if packet is None:
                if deadline is not None and time.monotonic() >= deadline:
                    return
                if keepalive_ping:
                    self.ping()
                continue
            if packet.ptype == 3:
                topic, payload, _, retain = parse_publish(packet)
                yield Message(topic, payload, retain)
            elif packet.ptype == 14:
                return

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.disconnect()

