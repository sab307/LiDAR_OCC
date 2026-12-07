"""Lossless coding of one sector chunk (a small block of the range image).

Steps: predict each pixel from its left neighbour (first column: from the
pixel above), zigzag the residual so small +/- values become small unsigned
numbers, split 16-bit residuals into a low-byte plane and a high-byte plane,
then run a general-purpose compressor. Every chunk decodes on its own.
"""
from __future__ import annotations

import zlib

import numpy as np

from . import wire

try:  # optional, not available by default on every distro
    import lz4.block as _lz4
except Exception:  # pragma: no cover
    _lz4 = None


def lz4_available():
    return _lz4 is not None


def _residual(a):
    """Left-neighbour prediction residual, modular in the array's dtype."""
    pred = np.zeros_like(a)
    pred[:, 1:] = a[:, :-1]
    pred[1:, 0] = a[:-1, 0]
    return a - pred  # unsigned wrap-around is intended


def _unresidual(d):
    out = d.copy()
    out[:, 0] = np.cumsum(d[:, 0], dtype=d.dtype)
    return np.cumsum(out, axis=1, dtype=d.dtype)


def _zigzag(d, bits):
    s = d.view(np.int16 if bits == 16 else np.int8)
    return ((s << 1) ^ (s >> (bits - 1))).view(d.dtype)


def _unzigzag(z):
    one = z.dtype.type(1)
    return (z >> one) ^ (z.dtype.type(0) - (z & one))


def _compress(raw, codec, level):
    if codec == wire.CODEC_ZLIB:
        return zlib.compress(raw, level)
    if codec == wire.CODEC_LZ4:
        if _lz4 is None:
            raise RuntimeError("lz4 requested but python lz4 is not installed")
        return _lz4.compress(raw, store_size=False)
    return raw


def encode_block(rng, inten=None, codec=wire.CODEC_ZLIB, level=1):
    """Encode a block.

    rng:   (rows, n_cols) uint16, range in transmit units, 0 = no return
    inten: (rows, n_cols) uint8 or None
    Returns (codec_used, payload). Falls back to CODEC_RAW when compression
    does not help, so the payload never exceeds rows*n_cols*3 bytes.
    """
    rng = np.ascontiguousarray(rng, dtype=np.uint16)
    z = _zigzag(_residual(rng), 16).T  # .T -> column-major byte order
    parts = [(z & 0xFF).astype(np.uint8).tobytes(), (z >> 8).astype(np.uint8).tobytes()]
    if inten is not None:
        inten = np.ascontiguousarray(inten, dtype=np.uint8)
        parts.append(_zigzag(_residual(inten), 8).T.tobytes())
    raw = b"".join(parts)
    if codec == wire.CODEC_RAW:
        return wire.CODEC_RAW, raw
    comp = _compress(raw, codec, level)
    if len(comp) >= len(raw):
        return wire.CODEC_RAW, raw
    return codec, comp


def decode_block(payload, codec, rows, n_cols, has_intensity):
    """Inverse of encode_block. Returns (rng uint16, inten uint8 or None).

    Raises ValueError on any malformed input.
    """
    n = rows * n_cols
    want = n * (3 if has_intensity else 2)
    try:
        if codec == wire.CODEC_ZLIB:
            raw = zlib.decompress(payload)
        elif codec == wire.CODEC_LZ4:
            if _lz4 is None:
                raise ValueError("lz4 chunk received but python lz4 is not installed")
            raw = _lz4.decompress(payload, uncompressed_size=want)
        elif codec == wire.CODEC_RAW:
            raw = payload
        else:
            raise ValueError("unknown codec %d" % codec)
    except ValueError:
        raise
    except Exception as exc:
        raise ValueError("decompression failed: %s" % exc)
    if len(raw) != want:
        raise ValueError("decoded size %d, expected %d" % (len(raw), want))
    buf = np.frombuffer(raw, dtype=np.uint8)
    lo = buf[:n].astype(np.uint16)
    hi = buf[n:2 * n].astype(np.uint16)
    z = (lo | (hi << 8)).reshape(n_cols, rows).T
    rng = _unresidual(_unzigzag(np.ascontiguousarray(z)))
    inten = None
    if has_intensity:
        zi = buf[2 * n:].reshape(n_cols, rows).T
        inten = _unresidual(_unzigzag(np.ascontiguousarray(zi)))
    return rng, inten
