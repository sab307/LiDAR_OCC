"""Sender side: turn one range image into self-describing datagram bodies."""
from __future__ import annotations

from collections import namedtuple

import numpy as np

from . import codec, fec, wire

#: one operating point of the quality ladder
Level = namedtuple("Level", "col_step range_unit_mm fps_div crop_deg")

DEFAULT_LADDER = (
    Level(1, 4, 1, 360),
    Level(1, 10, 1, 360),
    Level(1, 10, 1, 240),
    Level(2, 10, 1, 240),
    Level(2, 10, 1, 180),
    Level(4, 10, 1, 180),
    Level(4, 10, 2, 180),
)


def parse_ladder(text):
    """Parse 'col_step:range_unit_mm:fps_div:crop_deg,...' into Levels."""
    levels = []
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        parts = [int(p) for p in item.split(":")]
        if len(parts) != 4:
            raise ValueError("ladder entry needs 4 numbers: %r" % item)
        lv = Level(*parts)
        if lv.col_step < 1 or lv.col_step > 255 or not 1 <= lv.range_unit_mm <= 255:
            raise ValueError("ladder entry out of range: %r" % item)
        if lv.fps_div < 1 or not 1 <= lv.crop_deg <= 360:
            raise ValueError("ladder entry out of range: %r" % item)
        levels.append(lv)
    if not levels:
        raise ValueError("empty ladder")
    return tuple(levels)


def level_cost(level):
    """Nominal relative bitrate of a level (1.0 = full quality)."""
    q = 1.0 if level.range_unit_mm <= 4 else 0.9
    return q * (level.crop_deg / 360.0) / (level.col_step * level.fps_div)


def select_columns(width, col_step, crop_deg, crop_center_col):
    """Column indices to send, in transmit order (may wrap past width)."""
    n_grid = width // col_step
    if crop_deg >= 360:
        return np.arange(n_grid) * col_step
    half = max(1, int(round(n_grid * crop_deg / 360.0 / 2.0)))
    centre = int(round(crop_center_col / float(col_step))) % n_grid
    return ((np.arange(centre - half, centre + half) % n_grid) * col_step)


class FrameEncoder(object):
    """Encode frames into (type, frame_header+body) pairs ready for the pacer.

    max_datagram is the largest UDP payload we may produce, our own headers
    included. A chunk that compresses badly is split in half until it fits.

    chunk_cols is the largest number of columns per chunk. With
    adaptive_chunks, the chunk width of a frame is chosen from the previous
    frame's compressed size per column (its size_quantile percentile), so that
    most chunks fit in one datagram the first time and are compressed once
    instead of being split and compressed again.
    """

    def __init__(self, max_datagram=1150, chunk_cols=16, codec_id=wire.CODEC_ZLIB,
                 compress_level=1, adaptive_chunks=True, fill_fraction=0.9,
                 size_quantile=90.0):
        if max_datagram < wire.DATA_OVERHEAD + 3 * 128:
            raise ValueError("max_datagram too small for a single column")
        self.max_payload = max_datagram - wire.DATA_OVERHEAD
        self.chunk_cols = int(max(1, min(255, chunk_cols)))
        self.codec_id = codec_id
        self.compress_level = compress_level
        self.adaptive_chunks = adaptive_chunks
        self.fill_fraction = fill_fraction
        self.size_quantile = size_quantile
        self.frame_id = 0
        self._bytes_per_col = None  # estimate from the previous frame
        self._estimate_key = None   # (rows, has_intensity) the estimate belongs to
        self.chunk_cols_now = self.chunk_cols  # chunk width used for the last frame
        self.splits = 0                        # chunks split because they did not fit

    def _chunk_width(self, key):
        if not self.adaptive_chunks or self._bytes_per_col is None or key != self._estimate_key:
            return self.chunk_cols
        n = int(self.max_payload * self.fill_fraction // max(1.0, self._bytes_per_col))
        return max(1, min(self.chunk_cols, n))

    def _encode_span(self, planes, a, b, cols, out, sizes):
        """Encode selected columns a..b-1; split in half while the payload is too big."""
        codec_used, payload = planes.encode(a, b, self.codec_id, self.compress_level)
        n = b - a
        if len(payload) > self.max_payload and n > 1:
            self.splits += 1
            mid = a + n // 2
            self._encode_span(planes, a, mid, cols, out, sizes)
            self._encode_span(planes, mid, b, cols, out, sizes)
            return
        if len(payload) > self.max_payload:
            raise ValueError("a single column does not fit in max_datagram")
        sizes.append(len(payload) / float(n))
        out.append(wire.pack_body(int(cols[a]), n, codec_used, payload))

    def encode(self, range_img, intensity_img, sensor_ts_ns, level, in_unit_mm=4,
               destaggered=True, crop_center_col=None, fec_percent=0):
        """Return a list of (packet_type, bytes) for one frame.

        range_img:     (rows, width) uint16 in units of in_unit_mm, 0 = no return
        intensity_img: (rows, width) uint8 or None
        """
        rows, width = range_img.shape
        if width % level.col_step:
            raise ValueError("width %d not divisible by col_step %d" % (width, level.col_step))
        if crop_center_col is None:
            crop_center_col = width // 2
        cols = select_columns(width, level.col_step, level.crop_deg, crop_center_col)
        rng = range_img[:, cols]
        if level.range_unit_mm != in_unit_mm:
            scaled = np.rint(rng.astype(np.float32) * (in_unit_mm / float(level.range_unit_mm)))
            rng = np.minimum(scaled, 65535).astype(np.uint16)
        inten = None if intensity_img is None else intensity_img[:, cols]

        # Whole-frame preparation: prediction, zigzag and byte planes once per frame.
        planes = codec.FramePlanes(rng, inten)
        key = (rows, inten is not None)
        step = self._chunk_width(key)
        self.chunk_cols_now = step
        bodies = []
        sizes = []  # compressed bytes per column of every chunk sent
        for a in range(0, len(cols), step):
            self._encode_span(planes, a, min(len(cols), a + step), cols, bodies, sizes)
        if sizes:
            self._bytes_per_col = float(np.percentile(sizes, self.size_quantile))
            self._estimate_key = key

        n_groups = fec.groups_for(len(bodies), fec_percent)
        flags = (wire.FLAG_DESTAGGERED if destaggered else 0) | \
                (wire.FLAG_INTENSITY if inten is not None else 0)
        fid = self.frame_id
        self.frame_id = (self.frame_id + 1) & 0xFFFF

        def hdr(idx):
            return wire.pack_frame(wire.FrameHdr(
                fid, int(sensor_ts_ns) & 0xFFFFFFFFFFFFFFFF, idx, len(bodies), n_groups,
                flags, rows, width, level.col_step, level.range_unit_mm))

        out = [(wire.T_DATA, hdr(i) + body) for i, body in enumerate(bodies)]
        for j, rep in enumerate(fec.make_repairs(bodies, n_groups)):
            out.append((wire.T_FEC, hdr(j) + rep))
        return out
