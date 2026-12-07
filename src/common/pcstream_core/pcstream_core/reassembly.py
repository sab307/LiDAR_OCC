"""Receiver side: collect chunks, repair with FEC, publish on time.

Rules (README "Receiver timing"):
  * a frame is finished when all its chunks are present, when a packet of a
    newer frame arrives, or when its deadline passes - whichever is first;
  * packets of frames older than the last finished one are dropped;
  * missing columns can be shown from an earlier frame, marked with their age.
"""
from __future__ import annotations

import numpy as np

from . import codec, fec, wire

NEVER = 65535


class FrameOut(object):
    """One finished frame, on the full-width sensor grid."""

    __slots__ = ("frame_id", "sensor_ts_ns", "rows", "width", "destaggered",
                 "has_intensity", "range_mm", "intensity", "col_age", "col_mask",
                 "chunks_expected", "chunks_received", "chunks_recovered",
                 "col_step", "range_unit_mm")

    @property
    def complete(self):
        return self.chunks_received + self.chunks_recovered >= self.chunks_expected


class _Assembly(object):
    __slots__ = ("hdr", "bodies", "repairs", "t_first")

    def __init__(self, hdr, now):
        self.hdr = hdr
        self.bodies = {}
        self.repairs = {}
        self.t_first = now


class Reassembler(object):
    def __init__(self, deadline_s=0.12, hole_fill=True, max_stale_frames=2):
        self.deadline_s = deadline_s
        self.hole_fill = hole_fill
        self.max_stale_frames = max_stale_frames
        self._cur = None
        self._last_done = None
        self._shape = None
        self._range = None
        self._inten = None
        self._age = None
        self.late_packets = 0
        self.bad_packets = 0

    def _reset_grid(self, rows, width):
        self._shape = (rows, width)
        self._range = np.zeros((rows, width), dtype=np.uint32)
        self._inten = np.zeros((rows, width), dtype=np.uint8)
        self._age = np.full(width, NEVER, dtype=np.uint16)

    def push(self, ptype, buf, now):
        """Feed one DATA or FEC datagram (whole datagram). Returns finished frames."""
        try:
            hdr = wire.unpack_frame(buf)
        except Exception:
            self.bad_packets += 1
            return []
        if hdr.rows == 0 or hdr.width_full == 0 or hdr.col_step == 0 \
                or hdr.chunk_count == 0 or hdr.range_unit_mm == 0:
            self.bad_packets += 1
            return []
        body = bytes(buf[wire.COMMON.size + wire.FRAME.size:])
        out = []
        if self._cur is not None and hdr.frame_id != self._cur.hdr.frame_id:
            if wire.frame_newer(hdr.frame_id, self._cur.hdr.frame_id):
                out.append(self._finish())
            else:
                self.late_packets += 1
                return out
        if self._cur is None:
            if self._last_done is not None and not wire.frame_newer(hdr.frame_id, self._last_done):
                # leftovers of the frame we just finished (e.g. unused FEC) are not "late"
                if hdr.frame_id != self._last_done:
                    self.late_packets += 1
                return out
            self._cur = _Assembly(hdr, now)
        a = self._cur
        if ptype == wire.T_DATA:
            if hdr.chunk_idx < a.hdr.chunk_count:
                a.bodies[hdr.chunk_idx] = body
        elif ptype == wire.T_FEC:
            a.repairs[hdr.chunk_idx] = body
        if len(a.bodies) >= a.hdr.chunk_count:
            out.append(self._finish())
        return out

    def poll(self, now):
        """Call regularly; finishes the current frame when its deadline passed."""
        if self._cur is not None and now - self._cur.t_first >= self.deadline_s:
            return [self._finish()]
        return []

    def _finish(self):
        a = self._cur
        self._cur = None
        h = a.hdr
        self._last_done = h.frame_id
        if self._shape != (h.rows, h.width_full):
            self._reset_grid(h.rows, h.width_full)
        has_int = bool(h.flags & wire.FLAG_INTENSITY)

        recovered = fec.recover(a.bodies, h.chunk_count, a.repairs, h.fec_groups)
        n_received = len(a.bodies)
        n_recovered = 0
        self._age[self._age < NEVER] += 1
        for idx, body in list(a.bodies.items()) + list(recovered.items()):
            try:
                bh, payload = wire.unpack_body(body)
                if bh.n_cols == 0:
                    raise ValueError("empty chunk")
                rng, inten = codec.decode_block(payload, bh.codec, h.rows, bh.n_cols, has_int)
            except ValueError:
                self.bad_packets += 1
                if idx in a.bodies:
                    n_received -= 1
                continue
            cols = (bh.col_start + np.arange(bh.n_cols) * h.col_step) % h.width_full
            self._range[:, cols] = rng.astype(np.uint32) * h.range_unit_mm
            if inten is not None:
                self._inten[:, cols] = inten
            self._age[cols] = 0
            if idx in recovered:
                n_recovered += 1

        mask = self._age == 0
        if self.hole_fill and self.max_stale_frames > 0:
            on_grid = (np.arange(h.width_full) % h.col_step) == 0
            mask = mask | ((self._age <= self.max_stale_frames) & on_grid)

        f = FrameOut()
        f.frame_id = h.frame_id
        f.sensor_ts_ns = h.sensor_ts_ns
        f.rows, f.width = h.rows, h.width_full
        f.destaggered = bool(h.flags & wire.FLAG_DESTAGGERED)
        f.has_intensity = has_int
        f.range_mm = self._range.copy()
        f.intensity = self._inten.copy()
        f.col_age = self._age.copy()
        f.col_mask = mask
        f.chunks_expected = h.chunk_count
        f.chunks_received = n_received
        f.chunks_recovered = n_recovered
        f.col_step = h.col_step
        f.range_unit_mm = h.range_unit_mm
        return f
