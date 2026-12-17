"""UDP endpoints without any ROS dependency.

SenderEndpoint and ReceiverEndpoint contain all networking, pacing, feedback
and rate-control logic. The ROS nodes are thin wrappers around them, and the
tests drive them directly, so what the tests exercise is what the robot runs.
"""
from __future__ import annotations

import errno
import socket
import threading
import time
import zlib


from . import geometry, wire
from .packetizer import DEFAULT_LADDER, FrameEncoder
from .ratecontrol import DelayController, LevelSelector
from .reassembly import Reassembler

_M32 = 0xFFFFFFFF


def _now_us(now):
    return int(now * 1e6) & _M32


def _signed32(x):
    return ((x + 0x80000000) & _M32) - 0x80000000


def _open_socket(bind):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 21)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 21)
    except OSError:
        pass
    try:
        # Linux: set "don't fragment" so an oversized datagram fails loudly
        # (EMSGSIZE) instead of being IP-fragmented behind our back.
        sock.setsockopt(socket.IPPROTO_IP, 10, 2)  # IP_MTU_DISCOVER, IP_PMTUDISC_DO
    except OSError:
        pass
    sock.bind(bind)
    return sock


class SenderEndpoint(object):
    def __init__(self, dest, bind=("0.0.0.0", 0), ladder=DEFAULT_LADDER,
                 max_datagram=1150, chunk_cols=16, codec_id=wire.CODEC_ZLIB,
                 fec_percent=0, fec_auto=True, frame_period_s=0.1,
                 pace_fraction=0.6, wire_overhead=88, controller=None,
                 fixed_level=-1, start_level=3, in_unit_mm=4, destaggered=True,
                 crop_center_col=None, meta_interval_s=1.0, adaptive_chunks=True,
                 encode_thread=True):
        self.dest = (socket.gethostbyname(dest[0]), int(dest[1]))
        self.encoder = FrameEncoder(max_datagram, chunk_cols, codec_id,
                                    adaptive_chunks=adaptive_chunks)
        # encode_thread: submit() only stores the frame and a worker thread
        # encodes it, so the caller (the ROS image callback) is never blocked.
        self.encode_thread = encode_thread
        self.controller = controller or DelayController()
        self.selector = LevelSelector(
            ladder, start_index=fixed_level if fixed_level >= 0 else start_level)
        self.fixed_level = fixed_level
        self.fec_percent = fec_percent
        self.fec_auto = fec_auto
        self.frame_period_s = frame_period_s
        self.pace_fraction = pace_fraction
        self.wire_overhead = wire_overhead
        self.in_unit_mm = in_unit_mm
        self.destaggered = destaggered
        self.crop_center_col = crop_center_col
        self.meta_interval_s = meta_interval_s

        self._sock = _open_socket(bind)
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending = None       # encoded packets waiting for the pacer
        self._input = None         # latest submitted frame waiting for the encoder thread
        self._input_cond = threading.Condition(self._lock)
        self.encode_ms = 0.0       # smoothed encode time per frame
        self.last_encode_error = ""
        self._meta_parts = []
        self._seq = 0
        self._frame_counter = 0
        self._fec_now = fec_percent
        self._running = False
        self._threads = []
        self.measured_bps = 0.0
        self.rtt_s = None
        self.stats_counters = {
            "frames_in": 0, "frames_sent": 0, "frames_skipped": 0,
            "frames_replaced": 0, "packets_sent": 0, "bytes_sent": 0,
            "oversize_errors": 0, "send_errors": 0, "feedback_rx": 0,
            "frames_superseded": 0, "encode_errors": 0,
        }

    # -- lifecycle ---------------------------------------------------------
    def start(self):
        self._running = True
        loops = [self._pacer_loop, self._rx_loop]
        if self.encode_thread:
            loops.append(self._encode_loop)
        for fn in loops:
            t = threading.Thread(target=fn, daemon=True)
            t.start()
            self._threads.append(t)

    def stop(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
            self._input_cond.notify_all()
        for t in self._threads:
            t.join(timeout=1.0)
        self._sock.close()

    # -- input -------------------------------------------------------------
    def set_metadata(self, meta):
        """meta: compact metadata dict (see geometry.make_compact)."""
        blob = geometry.compact_to_bytes(meta)
        crc = zlib.crc32(blob) & _M32
        room = self.encoder.max_payload
        pieces = [blob[i:i + room] for i in range(0, len(blob), room)]
        parts = [wire.pack_meta(crc, i, len(pieces), p) for i, p in enumerate(pieces)]
        with self._lock:
            self._meta_parts = parts

    def submit(self, range_img, intensity_img, sensor_ts_ns):
        """Queue one frame for sending. Returns False when it was skipped
        because the current level sends only every Nth frame.

        With encode_thread the frame is only stored (the arrays are kept by
        reference, so the caller must not modify them afterwards) and the
        encoder thread encodes it; a frame still waiting when a newer one
        arrives is dropped (frames_superseded). Without encode_thread the
        frame is encoded here and encoding errors raise ValueError.
        """
        with self._lock:
            level = self.selector.level
            self.stats_counters["frames_in"] += 1
            self._frame_counter += 1
            if self._frame_counter % level.fps_div:
                self.stats_counters["frames_skipped"] += 1
                return False
            if self.encode_thread:
                if self._input is not None:
                    self.stats_counters["frames_superseded"] += 1
                self._input = (range_img, intensity_img, sensor_ts_ns)
                self._input_cond.notify()
                return True
        self._encode_and_queue(range_img, intensity_img, sensor_ts_ns)
        return True

    def _encode_and_queue(self, range_img, intensity_img, sensor_ts_ns):
        """Encode one frame with the current level and FEC, hand it to the pacer."""
        with self._lock:
            level = self.selector.level
            fec_pct = self._fec_now
        t0 = time.monotonic()
        packets = self.encoder.encode(
            range_img, intensity_img, sensor_ts_ns, level, self.in_unit_mm,
            self.destaggered, self.crop_center_col, fec_pct)
        dt_ms = (time.monotonic() - t0) * 1e3
        with self._cond:
            if self.encode_ms <= 0:
                self.encode_ms = dt_ms
            else:
                self.encode_ms += 0.2 * (dt_ms - self.encode_ms)
            if self._pending is not None:
                self.stats_counters["frames_replaced"] += 1
            self._pending = (packets, level)
            self._cond.notify()

    def _encode_loop(self):
        while self._running:
            with self._input_cond:
                while self._running and self._input is None:
                    self._input_cond.wait(timeout=0.1)
                job, self._input = self._input, None
            if job is None:
                continue
            try:
                self._encode_and_queue(*job)
            except ValueError as exc:
                with self._lock:
                    self.stats_counters["encode_errors"] += 1
                    self.last_encode_error = str(exc)

    # -- threads -----------------------------------------------------------
    def _send(self, ptype, tail):
        now = time.monotonic()
        dgram = wire.pack_common(ptype, self._seq, _now_us(now)) + tail
        self._seq = (self._seq + 1) & _M32
        try:
            self._sock.sendto(dgram, self.dest)
        except OSError as exc:
            key = "oversize_errors" if exc.errno == errno.EMSGSIZE else "send_errors"
            self.stats_counters[key] += 1
            return 0
        self.stats_counters["packets_sent"] += 1
        self.stats_counters["bytes_sent"] += len(dgram)
        return len(dgram) + self.wire_overhead

    def _pacer_loop(self):
        next_meta = 0.0
        while self._running:
            with self._cond:
                if self._pending is None:
                    self._cond.wait(timeout=0.1)
                job = self._pending
                self._pending = None
                meta_parts = self._meta_parts
            now = time.monotonic()
            with self._lock:
                self.controller.on_tick(now)
            if meta_parts and now >= next_meta:
                for part in meta_parts:
                    self._send(wire.T_META, part)
                next_meta = now + self.meta_interval_s
            if job is None:
                continue
            packets, level = job
            gap = self.frame_period_s * self.pace_fraction / max(1, len(packets))
            t0 = time.monotonic()
            wire_bytes = 0
            for i, (ptype, tail) in enumerate(packets):
                delay = t0 + i * gap - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                wire_bytes += self._send(ptype, tail)
            inst = wire_bytes * 8.0 / (self.frame_period_s * level.fps_div)
            with self._lock:
                self.stats_counters["frames_sent"] += 1
                if self.measured_bps <= 0:
                    self.measured_bps = inst
                else:
                    self.measured_bps += 0.3 * (inst - self.measured_bps)

    def _rx_loop(self):
        self._sock.settimeout(0.1)
        while self._running:
            try:
                buf, _addr = self._sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                if not self._running:
                    break
                continue
            c = wire.unpack_common(buf)
            if c is None or c.type != wire.T_FEEDBACK:
                continue
            try:
                fb = wire.unpack_feedback(buf)
            except Exception:
                continue
            now = time.monotonic()
            with self._lock:
                self.stats_counters["feedback_rx"] += 1
                self.rtt_s = max(0.0, _signed32(_now_us(now) - fb.echo_send_ts_us - fb.hold_us) * 1e-6)
                target = self.controller.on_feedback(now, fb, self.measured_bps)
                if self.fixed_level < 0:
                    before = self.selector.index
                    self.selector.update(now, target, self.measured_bps)
                    after = self.selector.index
                    if after != before:
                        # re-base the measurement on the new level's expected rate
                        self.selector.index = before
                        est = self.selector.estimate(after, self.measured_bps)
                        self.selector.index = after
                        self.measured_bps = est
                if self.fec_auto:
                    lossy = self.controller.loss_ewma > 0.01
                    self._fec_now = max(self.fec_percent, 15) if lossy else self.fec_percent

    def stats(self):
        with self._lock:
            s = dict(self.stats_counters)
            lv = self.selector.level
            s.update({
                "level_index": self.selector.index,
                "col_step": lv.col_step, "range_unit_mm": lv.range_unit_mm,
                "fps_div": lv.fps_div, "crop_deg": lv.crop_deg,
                "target_bps": self.controller.target_bps,
                "measured_bps": self.measured_bps,
                "qdelay_ms": self.controller.qdelay_s * 1e3,
                "loss": self.controller.loss_ewma,
                "fec_percent": self._fec_now,
                "rtt_ms": None if self.rtt_s is None else self.rtt_s * 1e3,
                "encode_ms": self.encode_ms,
                "chunk_cols": self.encoder.chunk_cols_now,
                "chunk_splits": self.encoder.splits,
            })
        return s


class ReceiverEndpoint(object):
    def __init__(self, bind=("0.0.0.0", 47000), on_frame=None, on_meta=None,
                 allowed_sender=None, deadline_s=0.12, hole_fill=True,
                 max_stale_frames=2, feedback_interval_s=0.1):
        self.on_frame = on_frame
        self.on_meta = on_meta
        self.allowed_sender = allowed_sender or None
        self.feedback_interval_s = feedback_interval_s
        self.reasm = Reassembler(deadline_s, hole_fill, max_stale_frames)
        self._sock = _open_socket(bind)
        self.port = self._sock.getsockname()[1]
        self._running = False
        self._thread = None
        self._peer = None
        self._seq = 0
        self._highest = None
        self._reported_highest = None
        self._cum = 0
        self._int_rx = 0
        self._owd_ref = None
        self._owd_min = None
        self._owd_sum = 0
        self._last_send_ts = 0
        self._last_rx_time = 0.0
        self._int_frames = 0
        self._int_complete = 0
        self._meta_crc = None
        self._meta_buf = {}
        self._lock = threading.Lock()
        self.counters = {
            "packets": 0, "bytes": 0, "frames": 0, "frames_complete": 0,
            "chunks_expected": 0, "chunks_received": 0, "chunks_recovered": 0,
            "foreign": 0,
        }

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        self._sock.close()

    def _track(self, c, now):
        self._cum += 1
        self._int_rx += 1
        if self._highest is None or _signed32(c.seq - self._highest) > 0:
            self._highest = c.seq
        if self._reported_highest is None:
            self._reported_highest = (c.seq - 1) & _M32
        diff = (_now_us(now) - c.send_ts_us) & _M32
        if self._owd_ref is None:
            self._owd_ref = diff
        rel = _signed32(diff - self._owd_ref)
        self._owd_min = rel if self._owd_min is None else min(self._owd_min, rel)
        self._owd_sum += rel
        self._last_send_ts = c.send_ts_us
        self._last_rx_time = now

    def _send_feedback(self, now):
        if self._peer is None or self._int_rx == 0:
            return  # silence lets the sender's feedback timeout act
        expected = _signed32(self._highest - self._reported_highest)
        expected = max(self._int_rx, min(expected, 0xFFFF))
        fb = wire.Feedback(
            self._highest, self._cum & _M32, min(expected, 0xFFFF),
            min(self._int_rx, 0xFFFF), self._owd_min,
            int(self._owd_sum / self._int_rx), self._last_send_ts,
            int((now - self._last_rx_time) * 1e6) & _M32,
            min(self._int_complete, 0xFFFF), min(self._int_frames, 0xFFFF))
        dgram = wire.pack_common(wire.T_FEEDBACK, self._seq, _now_us(now)) + wire.pack_feedback(fb)
        self._seq = (self._seq + 1) & _M32
        try:
            self._sock.sendto(dgram, self._peer)
        except OSError:
            pass
        self._reported_highest = self._highest
        self._int_rx = 0
        self._owd_min = None
        self._owd_sum = 0
        self._int_frames = 0
        self._int_complete = 0

    def _on_meta(self, buf):
        try:
            h, part = wire.unpack_meta(buf)
        except Exception:
            return
        if h.meta_crc == self._meta_crc or h.part_count == 0 or h.part_idx >= h.part_count:
            return
        parts = self._meta_buf.setdefault(h.meta_crc, {})
        parts[h.part_idx] = bytes(part)
        if len(parts) < h.part_count:
            return
        blob = b"".join(parts[i] for i in range(h.part_count))
        self._meta_buf.clear()
        if zlib.crc32(blob) & _M32 != h.meta_crc:
            return
        try:
            meta = geometry.compact_from_bytes(blob)
        except Exception:
            return
        self._meta_crc = h.meta_crc
        if self.on_meta:
            self.on_meta(meta)

    def _loop(self):
        self._sock.settimeout(0.005)
        next_fb = time.monotonic() + self.feedback_interval_s
        while self._running:
            frames = []
            try:
                buf, addr = self._sock.recvfrom(2048)
            except socket.timeout:
                buf = None
            except OSError:
                if not self._running:
                    break
                buf = None
            now = time.monotonic()
            if buf is not None:
                c = wire.unpack_common(buf)
                if c is None or (self.allowed_sender and addr[0] != self.allowed_sender):
                    self.counters["foreign"] += 1
                elif c.type in (wire.T_DATA, wire.T_FEC):
                    self._peer = addr
                    self.counters["packets"] += 1
                    self.counters["bytes"] += len(buf)
                    self._track(c, now)
                    frames = self.reasm.push(c.type, buf, now)
                elif c.type == wire.T_META:
                    self._peer = addr
                    self._track(c, now)  # META shares the sequence space
                    self._on_meta(buf)
            frames += self.reasm.poll(now)
            for f in frames:
                self._int_frames += 1
                self._int_complete += 1 if f.complete else 0
                with self._lock:
                    self.counters["frames"] += 1
                    self.counters["frames_complete"] += 1 if f.complete else 0
                    self.counters["chunks_expected"] += f.chunks_expected
                    self.counters["chunks_received"] += f.chunks_received
                    self.counters["chunks_recovered"] += f.chunks_recovered
                if self.on_frame:
                    self.on_frame(f)
            if now >= next_fb:
                self._send_feedback(now)
                next_fb = now + self.feedback_interval_s

    def stats(self):
        with self._lock:
            s = dict(self.counters)
        s["late_packets"] = self.reasm.late_packets
        s["bad_packets"] = self.reasm.bad_packets
        return s


def frame_to_points(frame, lut):
    """Convenience: FrameOut + lookup table -> structured point array."""
    return geometry.cloud_from_frame(
        frame.range_mm, frame.intensity, frame.col_mask, frame.col_age, lut)


__all__ = ["SenderEndpoint", "ReceiverEndpoint", "frame_to_points"]
