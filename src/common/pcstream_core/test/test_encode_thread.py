"""SenderEndpoint with the encoder thread: submit() returns at once, the
newest frame wins under overload, and what arrives is still bit-exact."""
import threading
import time

import numpy as np
import pytest

from pcstream_core import synth
from pcstream_core.endpoints import ReceiverEndpoint, SenderEndpoint


def _link(**sender_kwargs):
    got = []
    done = threading.Event()

    def on_frame(f):
        got.append(f)
        done.set()
    rx = ReceiverEndpoint(bind=("127.0.0.1", 0), on_frame=on_frame, deadline_s=0.3)
    tx = SenderEndpoint(("127.0.0.1", rx.port), fixed_level=0, fec_auto=False,
                        frame_period_s=0.05, **sender_kwargs)
    rx.start()
    tx.start()
    return rx, tx, got, done


@pytest.mark.parametrize("encode_thread", [True, False])
def test_frame_arrives_bit_exact(encode_thread):
    rx, tx, got, done = _link(encode_thread=encode_thread)
    try:
        rng, inten = synth.SyntheticScene(seed=8).frame(0.0)
        assert tx.submit(rng, inten, 123)
        assert done.wait(3.0)
        f = got[-1]
        assert f.sensor_ts_ns == 123 and f.complete
        assert np.array_equal(f.range_mm, rng.astype(np.uint32) * 4)
        assert np.array_equal(f.intensity, inten)
        assert tx.stats()["encode_ms"] > 0
    finally:
        tx.stop()
        rx.stop()


def test_submit_does_not_block_and_newest_frame_wins():
    rx, tx, got, done = _link(encode_thread=True)
    slow = tx.encoder.encode

    def slow_encode(*a, **k):
        time.sleep(0.2)  # an encode much slower than the submit rate
        return slow(*a, **k)
    tx.encoder.encode = slow_encode
    try:
        sc = synth.SyntheticScene(seed=9)
        frames = [sc.frame(0.1 * k) for k in range(6)]
        t0 = time.monotonic()
        for k, (rng, inten) in enumerate(frames):
            tx.submit(rng, inten, 1000 + k)
        assert time.monotonic() - t0 < 0.1        # the caller was never blocked
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and (not got or got[-1].sensor_ts_ns != 1005):
            time.sleep(0.02)
        assert got and got[-1].sensor_ts_ns == 1005  # newest frame was sent
        assert tx.stats()["frames_superseded"] >= 3  # older ones were dropped, not queued
        rng, inten = frames[-1]
        assert np.array_equal(got[-1].range_mm, rng.astype(np.uint32) * 4)
    finally:
        tx.stop()
        rx.stop()


def test_encode_error_is_counted_not_raised():
    rx, tx, got, done = _link(encode_thread=True)
    try:
        rng, _ = synth.SyntheticScene(seed=10).frame(0.0)
        tx.encoder.max_payload = 1   # not even one column fits: encode raises ValueError
        assert tx.submit(rng, None, 1)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and tx.stats()["encode_errors"] == 0:
            time.sleep(0.02)
        assert tx.stats()["encode_errors"] == 1
        assert tx.last_encode_error
    finally:
        tx.stop()
        rx.stop()
