#!/usr/bin/env python3
"""BSON for the M0.1 contract fixture: decode what the product sends, encode what the
negative-control publisher needs. Stdlib only (struct), same constraint as botctrl.

Why this file exists at all: the producer wraps every outbound payload as
{'d': <object>} and encodes it with nlohmann::json::to_bson (xbot_monitoring.cpp:120-127
try_publish_all). The app and striga_cli read the same bytes. A fixture that cannot
decode them cannot pin their keys, so the codec is the load-bearing part.

Two rules this codec follows, both learned the hard way on this task:

* A refusal names its own reason and its offset. "document length out of range" with no
  offset is how the first version of this fixture reported 64 deviations that were all
  one encoder bug in its own synthetic publisher. Every error here says where it was.
* Decoding is total over the types the producer can emit. An unhandled type is an
  error, not a skip: silently dropping a value would let a key disappear from the
  pinned set and still look like a pass.

Types covered are the BSON 1.1 set that bsoncxx/nlohmann can produce:
0x01 double, 0x02 utf-8, 0x03 document, 0x04 array, 0x05 binary, 0x08 boolean,
0x09 UTC datetime, 0x0A null, 0x0B regex, 0x10 int32, 0x11 timestamp, 0x12 int64,
0xFF minkey, 0x7F maxkey.
"""

import struct


class BsonError(Exception):
    """A document this decoder refuses. The message names the offset and the reason."""


# --------------------------------------------------------------------------
# decode
# --------------------------------------------------------------------------

def _cstr(data, i):
    try:
        j = data.index(b"\x00", i)
    except ValueError:
        raise BsonError("element name at offset %d is not null-terminated" % i)
    return data[i:j].decode("utf-8", "replace"), j + 1


def _doc(data, i, depth=0):
    if depth > 32:
        raise BsonError("document nesting exceeds 32 levels at offset %d" % i)
    if i + 4 > len(data):
        raise BsonError("document length field truncated at offset %d (have %d bytes)"
                        % (i, len(data) - i))
    size = struct.unpack_from("<i", data, i)[0]
    if size < 5:
        raise BsonError("document at offset %d declares length %d, minimum is 5" % (i, size))
    end = i + size
    if end > len(data):
        raise BsonError("document at offset %d declares %d bytes, only %d remain"
                        % (i, size, len(data) - i))
    out = {}
    pos = i + 4
    while pos < end - 1:
        t = data[pos]
        name, pos = _cstr(data, pos + 1)
        if t == 0x01:
            val, pos = struct.unpack_from("<d", data, pos)[0], pos + 8
        elif t == 0x02:
            ln = struct.unpack_from("<i", data, pos)[0]
            # BSON's int32 string length INCLUDES the terminating null, so the value
            # occupies exactly 4 + ln bytes. Reading it as 4 + ln + 1 was the bug this
            # file's first version had: it round-tripped against its own encoder and
            # failed on every document the product actually sent. The product (nlohmann
            # / bsoncxx) writes length-including-null, verified against the 2026-12-02
            # capture: 'action_name' declares 0x0d for the 12-character "Start mowing".
            if ln < 1 or pos + 4 + ln > end or data[pos + 4 + ln - 1] != 0x00:
                raise BsonError("string %r at offset %d declares length %d inside a %d-byte document"
                                % (name, pos, ln, size))
            val = data[pos + 4:pos + 4 + ln - 1].decode("utf-8", "replace")
            pos += 4 + ln
        elif t == 0x03:
            val, sub = _doc(data, pos, depth + 1)
            pos += sub
        elif t == 0x04:
            arr, sub = _doc(data, pos, depth + 1)
            val = [arr[k] for k in sorted(arr, key=lambda x: (len(x), x))]
            pos += sub
        elif t == 0x05:
            ln = struct.unpack_from("<i", data, pos)[0]
            if ln < 0 or pos + 5 + ln > end:
                raise BsonError("binary %r at offset %d declares length %d" % (name, pos, ln))
            val = Binary(data[pos + 5:pos + 5 + ln], data[pos + 4])
            pos += 5 + ln
        elif t == 0x08:
            val, pos = bool(data[pos]), pos + 1
        elif t == 0x09:
            val, pos = DateTime(struct.unpack_from("<q", data, pos)[0]), pos + 8
        elif t == 0x0A:
            val = None
        elif t == 0x0B:
            pattern, nxt = _cstr(data, pos)
            options, nxt = _cstr(data, nxt)
            val = Regex(pattern, options)
            pos = nxt
        elif t == 0x10:
            val, pos = struct.unpack_from("<i", data, pos)[0], pos + 4
        elif t == 0x11:
            val, pos = Timestamp(struct.unpack_from("<Q", data, pos)[0]), pos + 8
        elif t == 0x12:
            val, pos = struct.unpack_from("<q", data, pos)[0], pos + 8
        elif t == 0xFF:
            val, pos = MinKey(), pos
        elif t == 0x7F:
            val, pos = MaxKey(), pos
        else:
            raise BsonError("unhandled BSON type 0x%02x on key %r at offset %d" % (t, name, pos - 1))
        out[name] = val
    if data[end - 1] != 0x00:
        raise BsonError("document at offset %d is not terminated (last byte 0x%02x)"
                        % (i, data[end - 1]))
    return out, size


def decode(data):
    """Decode one complete BSON document. Trailing bytes are an error, not a warning:
    a producer that appends something we did not read is a contract change."""
    if not isinstance(data, (bytes, bytearray)):
        raise BsonError("expected bytes, got %s" % type(data).__name__)
    obj, size = _doc(bytes(data), 0)
    if size != len(data):
        raise BsonError("decoded %d of %d bytes - %d trailing bytes unread"
                        % (size, len(data), len(data) - size))
    return obj


class Binary(object):
    __slots__ = ("data", "subtype")

    def __init__(self, data, subtype):
        self.data, self.subtype = data, subtype

    def __repr__(self):
        return "Binary(%d bytes, subtype 0x%02x)" % (len(self.data), self.subtype)

    def __eq__(self, other):
        return isinstance(other, Binary) and (self.data, self.subtype) == (other.data, other.subtype)


class DateTime(object):
    __slots__ = ("millis",)

    def __init__(self, millis):
        self.millis = millis

    def __repr__(self):
        return "DateTime(%d ms)" % self.millis

    def __eq__(self, other):
        return isinstance(other, DateTime) and self.millis == other.millis


class Timestamp(object):
    __slots__ = ("raw",)

    def __init__(self, raw):
        self.raw = raw

    def __repr__(self):
        return "Timestamp(0x%016x)" % self.raw

    def __eq__(self, other):
        return isinstance(other, Timestamp) and self.raw == other.raw


class Regex(object):
    __slots__ = ("pattern", "options")

    def __init__(self, pattern, options):
        self.pattern, self.options = pattern, options

    def __repr__(self):
        return "/%s/%s" % (self.pattern, self.options)

    def __eq__(self, other):
        return isinstance(other, Regex) and (self.pattern, self.options) == (other.pattern, other.options)


class MinKey(object):
    def __repr__(self):
        return "MinKey()"


class MaxKey(object):
    def __repr__(self):
        return "MaxKey()"


# --------------------------------------------------------------------------
# encode (only what the negative-control publisher needs)
# --------------------------------------------------------------------------

def _enc_elem(name, value):
    if isinstance(value, bool):
        t, enc = 0x08, bytes([1 if value else 0])
    elif isinstance(value, int):
        t, enc = 0x12, struct.pack("<q", value)
    elif isinstance(value, float):
        t, enc = 0x01, struct.pack("<d", value)
    elif isinstance(value, str):
        raw = value.encode("utf-8")
        # length INCLUDES the terminating null, like the producer's encoder. Encoding
        # it without (len(raw)) makes a document this decoder can read and the product
        # cannot - which is exactly the asymmetry the negative-control publisher must
        # not introduce, because then a rename test would be testing the wrong thing.
        t, enc = 0x02, struct.pack("<i", len(raw) + 1) + raw + b"\x00"
    elif value is None:
        t, enc = 0x0A, b""
    elif isinstance(value, (list, tuple)):
        inner = b"".join(_enc_elem(str(k), v) for k, v in enumerate(value))
        t, enc = 0x04, struct.pack("<i", len(inner) + 5) + inner + b"\x00"
    elif isinstance(value, dict):
        inner = b"".join(_enc_elem(k, v) for k, v in value.items())
        t, enc = 0x03, struct.pack("<i", len(inner) + 5) + inner + b"\x00"
    else:
        raise ValueError("cannot encode %s as BSON" % type(value).__name__)
    # Element names are null-terminated with NO length prefix. Encoding them the MQTT
    # way (2-byte length) is the bug that made every document in the first capture
    # report 'length out of range' - see the note in the module docstring.
    return bytes([t]) + name.encode("utf-8") + b"\x00" + enc


def encode(document):
    """Encode a dict as a top-level BSON document."""
    if not isinstance(document, dict):
        raise ValueError("top level must be a dict, got %s" % type(document).__name__)
    inner = b"".join(_enc_elem(k, v) for k, v in document.items())
    return struct.pack("<i", len(inner) + 5) + inner + b"\x00"


# --------------------------------------------------------------------------
# key paths
# --------------------------------------------------------------------------

def key_paths(obj, prefix=""):
    """Dotted key paths of a decoded document; array elements are addressed '[]'.

    'pose.heading' and '[].action_id' are the forms the contract pins, because those
    are the strings the app switches on. A value type is not a key: this returns names
    only, so a type change is caught by the type report, not silently by a path match.
    """
    paths = set()
    if isinstance(obj, dict):
        for k, v in obj.items():
            p = "%s.%s" % (prefix, k) if prefix else k
            paths.add(p)
            paths |= key_paths(v, p)
    elif isinstance(obj, (list, tuple)):
        for v in obj:
            paths |= key_paths(v, prefix + "[]")
    return paths


def value_types(obj, prefix=""):
    """Dotted path -> type name, for the report. Types are reported, not asserted."""
    out = {}
    if isinstance(obj, dict):
        for k, v in obj.items():
            p = "%s.%s" % (prefix, k) if prefix else k
            if isinstance(v, (dict, list, tuple)):
                out.update(value_types(v, p))
            else:
                out[p] = type(v).__name__ if v is not None else "null"
    elif isinstance(obj, (list, tuple)):
        for v in obj:
            out.update(value_types(v, prefix + "[]"))
    return out


if __name__ == "__main__":
    # Round-trip self-check. Run: python3 bson_codec.py
    import sys
    cases = [
        {"d": 1.5},
        {"d": {"version": "0.1.x"}},
        {"d": [{"action_id": "mower_logic:idle/start_mowing", "action_name": "Start mowing",
                "enabled": True}]},
        {"d": {"pose": {"x": 0.0, "y": 0.0, "heading": 3.14}, "areas": [{"name": "front",
                                                                        "outline": [{"x": 0.0, "y": 0.0}]}]}},
        {"d": None},
        {"d": True, "n": 7, "neg": -1},
    ]
    bad = 0
    for c in cases:
        blob = encode(c)
        back = decode(blob)
        if back != c:
            print("ROUND-TRIP FAIL %r -> %r" % (c, back))
            bad += 1
    # Negative controls: the decoder must refuse, and say why.
    negatives = [
        (b"\x02\x00\x00\x00", "declared length shorter than the minimum"),
        (b"\xff\xff\xff\xff\x02", "absurd declared length"),
        (encode({"d": 1.0}) + b"\x00", "trailing byte"),
        (encode({"d": 1.0})[:-1], "missing terminator"),
        (b"\x08\x00\x00\x00\x05\x78\x00\x01\x02\x03\x04\x05\x06\x07\x08\x09\x0a\x0b\x0c\x0d\x0e",
         "binary subtype/length"),
    ]
    for blob, why in negatives:
        try:
            decode(blob)
            print("NEGATIVE CONTROL DID NOT REFUSE: %s" % why)
            bad += 1
        except BsonError as e:
            print("  refused (%s): %s" % (why, e))
    # Cross-instrument cases: these bytes were captured from the running product
    # (xbot_monitoring in striga-omdebug at b1fc5c8) on 2026-12-02, not produced by
    # encode() above. They are here because a round-trip against our own encoder
    # cannot contradict our own encoder: the first version of this codec round-tripped
    # cleanly and failed on every real document, because BSON's string length includes
    # the terminating null and we did not. A test with bytes from another instrument is
    # the only thing that catches that class.
    real = [
        ("220000000364001a0000000276657273696f6e000800000062316663356338000000",
         {"d": {"version": "b1fc5c8"}}),
        ("100000000164000000000000c0574000", {"d": 95.0}),
        ("850000000364007d00000003636f6e666967005a00000008646f636b5f73746174696f6e5f61745f686f6d6500"
         "00016d6f7765725f706f77657200000000000000e83f08706572696d657465725f6472795f72756e00001073656e"
         "736f725f6265686176696f72000100000000026e6f6465000c0000006d6f7765725f6c6f676963000000",
         {"d": {"config": {"dock_station_at_home": False, "mower_power": 0.75,
                           "perimeter_dry_run": False, "sensor_behavior": 1},
                "node": "mower_logic"}}),
    ]
    for hexstr, want in real:
        got = decode(bytes.fromhex(hexstr))
        if got != want:
            print("REAL-PAYLOAD DECODE FAIL: %r != %r" % (got, want))
            bad += 1
        else:
            print("  decoded a captured product document: %s" % sorted(key_paths(got)))
    print("bson_codec self-check: %s" % ("OK" if bad == 0 else "%d FAILURES" % bad))
    sys.exit(0 if bad == 0 else 1)
