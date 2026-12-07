"""Wire format: every datagram on the link is built and parsed here.

Datagram layout (network byte order, no padding):

    COMMON (12 B)   every datagram
    FRAME  (21 B)   DATA and FEC datagrams
    BODY   (6 B)    start of a chunk body, followed by the compressed payload

A FEC datagram carries COMMON + FRAME + the XOR of several chunk bodies.
See README.md, section "Wire format", for the field-by-field description.
"""
from __future__ import annotations

import struct
from collections import namedtuple

MAGIC = b"PC"
VERSION = 1

T_DATA = 1
T_FEC = 2
T_FEEDBACK = 3
T_META = 4

FLAG_DESTAGGERED = 0x01
FLAG_INTENSITY = 0x02

CODEC_RAW = 0
CODEC_ZLIB = 1
CODEC_LZ4 = 2

COMMON = struct.Struct("!2sBBII")
FRAME = struct.Struct("!HQHHBBBHBB")
BODY = struct.Struct("!HHBB")
FEEDBACK = struct.Struct("!IIHHiiIIHH")
META = struct.Struct("!IHH")

Common = namedtuple("Common", "magic version type seq send_ts_us")
FrameHdr = namedtuple(
    "FrameHdr",
    "frame_id sensor_ts_ns chunk_idx chunk_count fec_groups flags rows "
    "width_full col_step range_unit_mm",
)
BodyHdr = namedtuple("BodyHdr", "payload_len col_start n_cols codec")
Feedback = namedtuple(
    "Feedback",
    "highest_seq cum_received interval_expected interval_received "
    "owd_min_us owd_mean_us echo_send_ts_us hold_us frames_complete frames_total",
)
MetaHdr = namedtuple("MetaHdr", "meta_crc part_idx part_count")

#: bytes our own headers add in front of a chunk payload
DATA_OVERHEAD = COMMON.size + FRAME.size + BODY.size


def pack_common(ptype, seq, send_ts_us):
    return COMMON.pack(MAGIC, VERSION, ptype, seq & 0xFFFFFFFF, send_ts_us & 0xFFFFFFFF)


def unpack_common(buf):
    """Return Common or None when the datagram is not ours."""
    if len(buf) < COMMON.size:
        return None
    c = Common(*COMMON.unpack_from(buf, 0))
    if c.magic != MAGIC or c.version != VERSION:
        return None
    return c


def pack_frame(hdr):
    return FRAME.pack(*hdr)


def unpack_frame(buf, offset=COMMON.size):
    return FrameHdr(*FRAME.unpack_from(buf, offset))


def pack_body(col_start, n_cols, codec, payload):
    return BODY.pack(len(payload), col_start, n_cols, codec) + payload


def unpack_body(body):
    """Split a chunk body into (BodyHdr, payload). Raises ValueError if short."""
    if len(body) < BODY.size:
        raise ValueError("body shorter than its header")
    h = BodyHdr(*BODY.unpack_from(body, 0))
    end = BODY.size + h.payload_len
    if end > len(body):
        raise ValueError("body truncated")
    return h, body[BODY.size:end]


def pack_feedback(fb):
    return FEEDBACK.pack(*fb)


def unpack_feedback(buf, offset=COMMON.size):
    return Feedback(*FEEDBACK.unpack_from(buf, offset))


def pack_meta(meta_crc, part_idx, part_count, part):
    return META.pack(meta_crc, part_idx, part_count) + part


def unpack_meta(buf, offset=COMMON.size):
    h = MetaHdr(*META.unpack_from(buf, offset))
    return h, buf[offset + META.size:]


def frame_newer(a, b):
    """True when 16-bit frame id `a` is newer than `b` (wrap-around safe)."""
    d = (a - b) & 0xFFFF
    return d != 0 and d < 0x8000
