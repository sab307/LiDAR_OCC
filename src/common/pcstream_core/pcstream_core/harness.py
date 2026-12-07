"""ROS-free test harness: synthetic sensor -> sender -> impairment -> receiver.

Everything runs in one process over the loopback interface. Used by
tests/test_end_to_end.py and tools/loopback_demo.py.
"""
from __future__ import annotations

import threading
import time

import numpy as np

from . import geometry, synth
from .endpoints import ReceiverEndpoint, SenderEndpoint
from .impair import ImpairProxy


class Link(object):
    def __init__(self, proxy_kwargs=None, sender_kwargs=None, receiver_kwargs=None,
                 frame_period_s=0.1, seed=0, keep_frames=False):
        self.scene = synth.SyntheticScene(seed=seed)
        self.frame_period_s = frame_period_s
        self.keep_frames = keep_frames
        self.sent = {}          # sensor_ts_ns -> (range, intensity)
        self.frames = []        # FrameOut list (when keep_frames)
        self.frame_log = []     # (frame_id, complete, exact, n_cols)
        self.meta_rx = None
        self.lut = None
        self.points_last = 0
        self._lock = threading.Lock()

        self.receiver = ReceiverEndpoint(
            bind=("127.0.0.1", 0), on_frame=self._on_frame, on_meta=self._on_meta,
            **(receiver_kwargs or {}))
        self.proxy = ImpairProxy(("127.0.0.1", self.receiver.port), **(proxy_kwargs or {}))
        kw = dict(frame_period_s=frame_period_s)
        kw.update(sender_kwargs or {})
        self.sender = SenderEndpoint(("127.0.0.1", self.proxy.port), **kw)
        self.sender.set_metadata(self.scene.meta)
        self.history = []       # periodic sender stats snapshots
        self._n_fed = 0

    def _on_meta(self, meta):
        self.meta_rx = meta
        self.lut = geometry.build_lut(meta, destaggered=True)

    def _on_frame(self, f):
        with self._lock:
            src = self.sent.get(f.sensor_ts_ns)
        exact = None
        fresh = f.col_age == 0
        if src is not None and f.range_unit_mm == 4:
            exact = bool(np.array_equal(
                f.range_mm[:, fresh], src[0][:, fresh].astype(np.uint32) * 4)
                and np.array_equal(f.intensity[:, fresh], src[1][:, fresh]))
        if self.lut is not None:
            self.points_last = len(geometry.cloud_from_frame(
                f.range_mm, f.intensity, f.col_mask, f.col_age, self.lut))
        self.frame_log.append((f.frame_id, f.complete, exact, int(fresh.sum())))
        if self.keep_frames:
            self.frames.append(f)

    def start(self):
        self.receiver.start()
        self.proxy.start()
        self.sender.start()

    def stop(self):
        self.sender.stop()
        self.proxy.stop()
        self.receiver.stop()

    def run(self, duration_s, on_tick=None):
        """Feed frames in real time for duration_s. on_tick(link, t) is called per frame."""
        t0 = time.monotonic()
        k = self._n_fed
        n = int(round(duration_s / self.frame_period_s))
        for j in range(n):
            t = (k + j) * self.frame_period_s
            rng, inten = self.scene.frame(t)
            ts = int(t * 1e9) + 1
            with self._lock:
                self.sent[ts] = (rng, inten)
                for old in [key for key in self.sent if key < ts - int(3e9)]:
                    del self.sent[old]
            self.sender.submit(rng, inten, ts)
            self._n_fed += 1
            snap = self.sender.stats()
            snap["t"] = t
            self.history.append(snap)
            if on_tick:
                on_tick(self, t)
            delay = t0 + (j + 1) * self.frame_period_s - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        time.sleep(0.3)  # let the tail arrive

    def summary(self):
        log = list(self.frame_log)
        rs = self.receiver.stats()
        ss = self.sender.stats()
        n = max(1, len(log))
        return {
            "frames_sent": ss["frames_sent"],
            "frames_received": len(log),
            "frames_complete": sum(1 for x in log if x[1]),
            "complete_ratio": sum(1 for x in log if x[1]) / float(n),
            "all_exact": all(x[2] for x in log if x[2] is not None),
            "chunk_delivery": (rs["chunks_received"] + rs["chunks_recovered"])
            / float(max(1, rs["chunks_expected"])),
            "chunks_recovered": rs["chunks_recovered"],
            "sender": ss, "receiver": rs,
            "proxy_dropped_loss": self.proxy.dropped_loss,
            "proxy_dropped_queue": self.proxy.dropped_queue,
        }
