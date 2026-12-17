import numpy as np
import pytest

from pcstream_core import packetizer, reassembly, synth, wire
from pcstream_core.packetizer import Level

FULL = Level(1, 4, 1, 360)


@pytest.fixture(scope="module")
def scene():
    return synth.SyntheticScene(seed=5)


def _dgrams(packets, seq0=0):
    return [(t, wire.pack_common(t, seq0 + k, 0) + tail) for k, (t, tail) in enumerate(packets)]


def _feed(re, dgrams, now=0.0, drop=()):
    out = []
    for k, (t, d) in enumerate(dgrams):
        if k not in drop:
            out += re.push(t, d, now)
    return out


def test_every_datagram_fits_the_budget(scene):
    rng, inten = scene.frame(0.0)
    rs = np.random.RandomState(0)
    noise = rs.randint(0, 65536, rng.shape).astype(np.uint16)  # incompressible worst case
    for img in (rng, noise):
        for max_dgram in (1150, 700):
            enc = packetizer.FrameEncoder(max_datagram=max_dgram)
            pk = enc.encode(img, inten, 1, FULL, fec_percent=15)
            assert max(len(tail) for _, tail in pk) + wire.COMMON.size <= max_dgram


def test_lossless_full_frame(scene):
    rng, inten = scene.frame(0.0)
    enc = packetizer.FrameEncoder()
    out = _feed(reassembly.Reassembler(), _dgrams(enc.encode(rng, inten, 42, FULL)))
    assert len(out) == 1
    f = out[0]
    assert f.complete and f.sensor_ts_ns == 42 and f.destaggered and f.has_intensity
    assert np.array_equal(f.range_mm, rng.astype(np.uint32) * 4)
    assert np.array_equal(f.intensity, inten)
    assert f.col_mask.all()


def test_incompressible_frame_survives_splitting():
    rs = np.random.RandomState(1)
    rng = rs.randint(0, 65536, (32, 1024)).astype(np.uint16)
    enc = packetizer.FrameEncoder()
    out = _feed(reassembly.Reassembler(), _dgrams(enc.encode(rng, None, 0, FULL)))
    assert np.array_equal(out[0].range_mm, rng.astype(np.uint32) * 4)
    assert not out[0].has_intensity


def test_requantisation_error_is_bounded(scene):
    rng, inten = scene.frame(0.0)
    enc = packetizer.FrameEncoder()
    out = _feed(reassembly.Reassembler(), _dgrams(enc.encode(rng, inten, 0, Level(1, 10, 1, 360))))
    err = np.abs(out[0].range_mm.astype(np.int64) - rng.astype(np.int64) * 4)
    assert err.max() <= 5
    assert np.array_equal(out[0].range_mm == 0, rng == 0)


def test_lost_chunk_is_a_wedge_and_everything_else_is_exact(scene):
    rng, inten = scene.frame(0.0)
    enc = packetizer.FrameEncoder()
    re = reassembly.Reassembler(hole_fill=False)
    d = _dgrams(enc.encode(rng, inten, 0, FULL))
    assert _feed(re, d, drop={5}) == []          # incomplete: waits
    out = re.poll(1.0)                           # deadline passes
    f = out[0]
    assert not f.complete and f.chunks_received == f.chunks_expected - 1
    missing = np.flatnonzero(~f.col_mask)
    assert list(missing) == list(range(80, 96))  # chunk 5 = columns 80..95
    keep = f.col_mask
    assert np.array_equal(f.range_mm[:, keep], rng[:, keep].astype(np.uint32) * 4)


def test_hole_fill_uses_previous_frame_and_ages_out(scene):
    enc = packetizer.FrameEncoder()
    re = reassembly.Reassembler(hole_fill=True, max_stale_frames=2)
    r0, i0 = scene.frame(0.0)
    _feed(re, _dgrams(enc.encode(r0, i0, 0, FULL)))
    ages = []
    for k in range(1, 5):
        r, i = scene.frame(0.1 * k)
        _feed(re, _dgrams(enc.encode(r, i, k, FULL)), now=float(k), drop={5})
        f = re.poll(k + 1.0)[0]
        ages.append((int(f.col_age[80]), bool(f.col_mask[80])))
        if k == 1:
            assert np.array_equal(f.range_mm[:, 80:96], r0[:, 80:96].astype(np.uint32) * 4)
    assert ages == [(1, True), (2, True), (3, False), (4, False)]


def test_fec_repairs_a_loss_without_waiting(scene):
    rng, inten = scene.frame(0.0)
    enc = packetizer.FrameEncoder()
    re = reassembly.Reassembler(hole_fill=False)
    d = _dgrams(enc.encode(rng, inten, 0, FULL, fec_percent=15))
    assert _feed(re, d, drop={5, 40}) == []
    f = re.poll(1.0)[0]
    assert f.complete and f.chunks_recovered == 2
    assert np.array_equal(f.range_mm, rng.astype(np.uint32) * 4)


def test_newer_frame_finishes_the_old_one_and_late_packets_are_dropped(scene):
    enc = packetizer.FrameEncoder()
    re = reassembly.Reassembler(hole_fill=False)
    r, i = scene.frame(0.0)
    d0 = _dgrams(enc.encode(r, i, 0, FULL))
    d1 = _dgrams(enc.encode(r, i, 1, FULL))
    assert _feed(re, d0[:10]) == []
    out = re.push(d1[0][0], d1[0][1], 0.0)
    assert len(out) == 1 and out[0].frame_id == 0 and not out[0].complete
    assert re.push(d0[20][0], d0[20][1], 0.0) == [] and re.late_packets == 1
    out = _feed(re, d1[1:])
    assert len(out) == 1 and out[0].frame_id == 1 and out[0].complete


def test_decimation_and_crop_send_the_right_columns(scene):
    rng, inten = scene.frame(0.0)
    enc = packetizer.FrameEncoder()
    lv = Level(2, 4, 1, 180)
    out = _feed(reassembly.Reassembler(hole_fill=False),
                _dgrams(enc.encode(rng, inten, 0, lv, crop_center_col=0)))
    cols = np.flatnonzero(out[0].col_mask)
    want = np.concatenate([np.arange(0, 256, 2), np.arange(768, 1024, 2)])
    assert np.array_equal(cols, want)
    assert np.array_equal(out[0].range_mm[:, cols], rng[:, cols].astype(np.uint32) * 4)


def test_garbage_does_not_crash(scene):
    re = reassembly.Reassembler()
    rs = np.random.RandomState(2)
    for n in (0, 5, 33, 40, 200):
        buf = wire.pack_common(wire.T_DATA, 0, 0) + rs.bytes(n)
        re.push(wire.T_DATA, buf, 0.0)
        re.poll(10.0)
    rng, inten = scene.frame(0.0)
    d = _dgrams(packetizer.FrameEncoder().encode(rng, inten, 0, FULL))
    t, good = d[3]
    bad = good[:60] + bytes(b ^ 0xFF for b in good[60:])
    re2 = reassembly.Reassembler(hole_fill=False)
    _feed(re2, d[:3] + [(t, bad)] + d[4:])
    f = (re2.poll(5.0) or [None])[0]
    assert f is None or not f.col_mask[48:64].any()


def test_ladder_parsing():
    assert packetizer.parse_ladder("1:4:1:360, 2:10:2:180") == (Level(1, 4, 1, 360), Level(2, 10, 2, 180))
    for bad in ("", "1:4:1", "0:4:1:360", "1:4:1:400"):
        with pytest.raises(ValueError):
            packetizer.parse_ladder(bad)


@pytest.mark.parametrize("rows", [64, 128])
def test_adaptive_chunks_stop_splitting_and_stay_lossless(rows):
    meta = synth.default_meta(rows, 1024)
    sc = synth.SyntheticScene(meta, seed=7)
    fixed = packetizer.FrameEncoder(chunk_cols=16, adaptive_chunks=False)
    adaptive = packetizer.FrameEncoder(chunk_cols=16, adaptive_chunks=True)
    for k in range(3):
        rng, inten = sc.frame(0.1 * k)
        fixed.encode(rng, inten, k, FULL)
        before = adaptive.splits
        pk = adaptive.encode(rng, inten, k, FULL)
        out = _feed(reassembly.Reassembler(), _dgrams(pk))
        assert np.array_equal(out[0].range_mm, rng.astype(np.uint32) * 4)
        assert np.array_equal(out[0].intensity, inten)
    # after the first frame the estimate keeps chunks inside one datagram
    assert adaptive.splits - before <= 2
    assert adaptive.chunk_cols_now < 16
    assert fixed.splits > 10 * max(1, adaptive.splits - before)


def test_adaptive_chunks_reset_when_the_image_size_changes(scene):
    enc = packetizer.FrameEncoder(chunk_cols=16, adaptive_chunks=True)
    rng, inten = scene.frame(0.0)
    enc.encode(rng, inten, 1, FULL)
    enc.encode(rng, inten, 2, FULL)
    assert enc.chunk_cols_now <= 16
    enc.encode(rng, None, 3, FULL)  # different layout: estimate no longer applies
    assert enc.chunk_cols_now == 16
