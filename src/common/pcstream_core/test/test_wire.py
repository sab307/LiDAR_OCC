from pcstream_core import wire


def test_header_sizes_are_fixed():
    assert wire.COMMON.size == 12
    assert wire.FRAME.size == 21
    assert wire.BODY.size == 6
    assert wire.DATA_OVERHEAD == 39
    assert wire.FEEDBACK.size == 32


def test_common_roundtrip_and_rejects_foreign():
    buf = wire.pack_common(wire.T_DATA, 7, 123456)
    c = wire.unpack_common(buf)
    assert (c.type, c.seq, c.send_ts_us) == (wire.T_DATA, 7, 123456)
    assert wire.unpack_common(b"xx" + buf[2:]) is None
    assert wire.unpack_common(b"PC") is None
    assert wire.unpack_common(buf[:2] + b"\x63" + buf[3:]) is None


def test_frame_and_body_roundtrip():
    h = wire.FrameHdr(65535, 2 ** 63 + 5, 3, 64, 9, 3, 32, 1024, 2, 10)
    assert wire.unpack_frame(wire.pack_common(1, 0, 0) + wire.pack_frame(h)) == h
    body = wire.pack_body(1000, 16, wire.CODEC_ZLIB, b"abc")
    bh, payload = wire.unpack_body(body + b"\x00\x00")  # trailing FEC padding is ignored
    assert (bh.col_start, bh.n_cols, bh.codec, payload) == (1000, 16, wire.CODEC_ZLIB, b"abc")


def test_body_truncation_is_detected():
    body = wire.pack_body(0, 1, 0, b"abcdef")
    for cut in (2, len(body) - 1):
        try:
            wire.unpack_body(body[:cut])
        except ValueError:
            continue
        raise AssertionError("truncated body accepted")


def test_feedback_roundtrip():
    fb = wire.Feedback(10, 9, 5, 4, -300, 1200, 77, 88, 1, 2)
    buf = wire.pack_common(wire.T_FEEDBACK, 0, 0) + wire.pack_feedback(fb)
    assert wire.unpack_feedback(buf) == fb


def test_frame_newer_wraps():
    assert wire.frame_newer(1, 0)
    assert wire.frame_newer(0, 65535)
    assert not wire.frame_newer(65535, 0)
    assert not wire.frame_newer(5, 5)
