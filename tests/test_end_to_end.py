"""End-to-end tests over real UDP sockets on loopback, through the impairment proxy.

These run in real time (about 40 s in total) and need no ROS and no root.
"""
import pytest

from pcstream_core.harness import Link
from pcstream_core.ratecontrol import DelayController


def _run(duration, **kw):
    link = Link(**kw)
    link.start()
    try:
        link.run(duration)
        return link, link.summary()
    finally:
        link.stop()


def test_clean_link_is_lossless_and_complete():
    link, s = _run(2.0, sender_kwargs=dict(fixed_level=0))
    assert s["frames_received"] >= 18
    assert s["complete_ratio"] == 1.0
    assert s["all_exact"]
    assert link.meta_rx == link.scene.meta        # metadata arrived in-band
    assert link.points_last > 30000               # and a cloud was built from it
    assert s["sender"]["oversize_errors"] == 0
    assert s["sender"]["feedback_rx"] >= 10
    assert s["receiver"]["bad_packets"] == 0


def test_random_loss_costs_wedges_not_frames():
    link, s = _run(4.0, proxy_kwargs=dict(loss=0.02),
                   sender_kwargs=dict(fixed_level=0, fec_percent=0, fec_auto=False))
    assert s["frames_received"] >= 36             # every frame is still published
    assert 0.96 < s["chunk_delivery"] < 0.995     # about 2 % of each scan missing
    assert s["complete_ratio"] < 0.7              # most frames have a hole
    assert s["all_exact"]                         # what arrived is bit-exact


def test_fec_restores_most_frames_under_random_loss():
    link, s = _run(4.0, proxy_kwargs=dict(loss=0.02),
                   sender_kwargs=dict(fixed_level=0, fec_percent=15, fec_auto=False))
    assert s["chunks_recovered"] > 10
    assert s["chunk_delivery"] > 0.995
    assert s["complete_ratio"] > 0.8
    assert s["all_exact"]


def test_bottleneck_makes_the_sender_step_down_then_recover():
    link = Link(proxy_kwargs=dict(rate_bps=1.5e6, queue_s=0.4, delay_s=0.02),
                sender_kwargs=dict(start_level=0, controller=DelayController(start_bps=6e6)))
    link.start()
    try:
        # full quality needs about 4.4 Mbit/s; the link carries 1.5
        link.run(4.5)
        mid = link.sender.stats()
        tail = link.history[-15:]
        assert mid["level_index"] >= 3
        assert sum(h["measured_bps"] for h in tail) / len(tail) < 1.5e6
        assert sorted(h["qdelay_ms"] for h in tail)[len(tail) // 2] < 60
        assert link.summary()["frames_received"] >= 28   # frames kept flowing (level 6 halves the rate)
        # capacity returns: quality climbs back to the top
        link.proxy.rate_bps = 0.0
        link.run(11.0)
        assert link.sender.stats()["level_index"] <= 1
    finally:
        link.stop()


def test_blackout_halves_the_target_until_feedback_returns():
    link = Link(sender_kwargs=dict(start_level=0,
                                   controller=DelayController(start_bps=4e6, min_bps=300e3)))
    link.start()
    try:
        link.run(1.5)
        before = link.sender.stats()["target_bps"]
        link.proxy.loss = 1.0
        link.run(2.5)
        assert link.sender.stats()["target_bps"] <= before / 4
        link.proxy.loss = 0.0
        link.run(2.0)
        assert link.sender.stats()["feedback_rx"] > 15
        assert link.summary()["frames_received"] > 25
    finally:
        link.stop()


def test_wrong_sender_address_is_ignored():
    link, s = _run(1.0, receiver_kwargs=dict(allowed_sender="10.255.255.1"))
    assert s["frames_received"] == 0
    assert s["receiver"]["foreign"] > 50
