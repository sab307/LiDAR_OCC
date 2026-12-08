import numpy as np
import pytest

from pcstream_core import codec, synth, wire


def _roundtrip(rng, inten, codec_id):
    used, payload = codec.encode_block(rng, inten, codec_id)
    r2, i2 = codec.decode_block(payload, used, rng.shape[0], rng.shape[1], inten is not None)
    assert np.array_equal(r2, rng)
    if inten is not None:
        assert np.array_equal(i2, inten)
    return used, payload


@pytest.mark.parametrize("codec_id", [wire.CODEC_RAW, wire.CODEC_ZLIB])
def test_lossless_on_random_data(codec_id):
    rs = np.random.RandomState(1)
    rng = rs.randint(0, 65536, (32, 16)).astype(np.uint16)
    inten = rs.randint(0, 256, (32, 16)).astype(np.uint8)
    used, payload = _roundtrip(rng, inten, codec_id)
    # incompressible input must fall back to raw and never grow
    assert used == wire.CODEC_RAW
    assert len(payload) == 32 * 16 * 3


def test_lossless_edge_values_and_single_column():
    rng = np.array([[0, 65535, 0, 1], [65535, 0, 65535, 32768]], dtype=np.uint16)
    _roundtrip(rng, None, wire.CODEC_ZLIB)
    _roundtrip(rng[:, :1], np.array([[0], [255]], dtype=np.uint8), wire.CODEC_ZLIB)


def test_scene_compresses_and_is_lossless():
    rng, inten = synth.SyntheticScene(seed=3).frame(1.0)
    total = 0
    for a in range(0, rng.shape[1], 16):
        _, payload = _roundtrip(rng[:, a:a + 16], inten[:, a:a + 16], wire.CODEC_ZLIB)
        total += len(payload)
    assert total < 0.7 * rng.size * 3


def test_lz4_roundtrip_if_installed():
    if not codec.lz4_available():
        pytest.skip("python lz4 not installed")
    rng, inten = synth.SyntheticScene(seed=4).frame(0.0)
    _roundtrip(rng[:, :16], inten[:, :16], wire.CODEC_LZ4)


@pytest.mark.parametrize("payload,codec_id", [
    (b"", wire.CODEC_RAW), (b"\x00" * 10, wire.CODEC_ZLIB),
    (b"\x00" * 95, wire.CODEC_RAW), (b"abc", 99),
])
def test_malformed_input_raises_value_error(payload, codec_id):
    with pytest.raises(ValueError):
        codec.decode_block(payload, codec_id, 32, 1, True)


def _scene_images(rows=64, width=1024):
    rng, inten = synth.SyntheticScene(synth.default_meta(rows, width), seed=6).frame(0.4)
    return rng.astype(np.uint16), inten.astype(np.uint8)


@pytest.mark.parametrize("with_intensity", [True, False])
@pytest.mark.parametrize("codec_id", [wire.CODEC_RAW, wire.CODEC_ZLIB])
def test_frame_planes_match_encode_block(with_intensity, codec_id):
    rng, inten = _scene_images()
    noise = np.random.RandomState(2).randint(0, 65536, rng.shape).astype(np.uint16)
    for img in (rng, noise):
        it = inten if with_intensity else None
        planes = codec.FramePlanes(img, it)
        for a, b in ((0, 1), (0, 16), (7, 8), (100, 133), (1000, 1024)):
            expect = codec.encode_block(img[:, a:b], None if it is None else it[:, a:b], codec_id)
            assert planes.encode(a, b, codec_id) == expect


def test_frame_planes_rejects_bad_span_and_shape():
    rng, inten = _scene_images(32, 64)
    planes = codec.FramePlanes(rng, inten)
    for a, b in ((-1, 2), (5, 5), (60, 65)):
        with pytest.raises(ValueError):
            planes.raw(a, b)
    with pytest.raises(ValueError):
        codec.FramePlanes(rng, inten[:, :10])
