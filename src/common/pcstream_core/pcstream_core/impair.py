"""A small UDP impairment proxy for tests on one machine (no root needed).

    sender --> proxy (loss, rate limit with queue, delay, jitter) --> receiver
    sender <-- proxy (delay only)                                 <-- receiver

The rate limit models a bottleneck with a tail-drop queue: packets are
delayed while the queue is busy and dropped once the backlog exceeds queue_s,
which is how a cellular bearer shows congestion (delay first, loss later).
For tests on a real interface use tools/netem.sh instead.
"""
from __future__ import annotations

import heapq
import random
import socket
import threading
import time


class ImpairProxy(object):
    def __init__(self, dest, listen=("127.0.0.1", 0), loss=0.0, burst_len=1,
                 delay_s=0.0, jitter_s=0.0, rate_bps=0.0, queue_s=0.3, seed=1):
        self.dest = dest
        self.loss = loss
        self.burst_len = burst_len
        self.delay_s = delay_s
        self.jitter_s = jitter_s
        self.rate_bps = rate_bps
        self.queue_s = queue_s
        self._rng = random.Random(seed)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(listen)
        self._sock.settimeout(0.001)
        self.port = self._sock.getsockname()[1]
        self._client = None
        self._heap = []
        self._n = 0
        self._free_at = 0.0
        self._burst_left = 0
        self._running = False
        self._thread = None
        self.forwarded = 0
        self.dropped_loss = 0
        self.dropped_queue = 0

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        self._sock.close()

    def _schedule(self, when, data, dst):
        self._n += 1
        heapq.heappush(self._heap, (when, self._n, data, dst))

    def _forward(self, data, now):
        if self._burst_left > 0:
            self._burst_left -= 1
            self.dropped_loss += 1
            return
        if self.loss > 0 and self._rng.random() < self.loss / max(1, self.burst_len):
            self._burst_left = self.burst_len - 1
            self.dropped_loss += 1
            return
        release = now
        if self.rate_bps > 0:
            start = max(now, self._free_at)
            if start - now > self.queue_s:
                self.dropped_queue += 1
                return
            self._free_at = start + len(data) * 8.0 / self.rate_bps
            release = self._free_at
        release += self.delay_s
        if self.jitter_s > 0:
            release += self._rng.uniform(0.0, self.jitter_s)
        self.forwarded += 1
        self._schedule(release, data, self.dest)

    def _loop(self):
        while self._running:
            try:
                data, addr = self._sock.recvfrom(4096)
            except socket.timeout:
                data = None
            except OSError:
                break
            now = time.monotonic()
            if data is not None:
                if addr == self.dest:
                    if self._client is not None:
                        self._schedule(now + self.delay_s, data, self._client)
                else:
                    self._client = addr
                    self._forward(data, now)
            while self._heap and self._heap[0][0] <= now:
                _, _, out, dst = heapq.heappop(self._heap)
                try:
                    self._sock.sendto(out, dst)
                except OSError:
                    pass
