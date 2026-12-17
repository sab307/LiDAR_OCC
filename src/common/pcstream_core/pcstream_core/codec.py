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
    return _pack(b"".join(parts), codec, level)


def _pack(raw, codec, level):
    """Compress raw block bytes; fall back to CODEC_RAW when that does not help."""
    if codec == wire.CODEC_RAW:
        return wire.CODEC_RAW, raw
    comp = _compress(raw, codec, level)
    if len(comp) >= len(raw):
        return wire.CODEC_RAW, raw
    return codec, comp


class FramePlanes(object):
    """Whole-frame preparation for encode_block.

    encode_block predicts, zigzags and splits every chunk separately, which
    costs many small numpy calls per frame. FramePlanes does that work once
    for the whole (already column-selected) frame and keeps two predictions
    of every pixel, both as column-major byte planes:

      H: from the left neighbour  (used for all but a chunk's first column)
      V: from the pixel above     (used for a chunk's first column)

    encode(a, b) then only slices bytes and compresses. Its output is
    byte-identical to encode_block(rng[:, a:b], inten[:, a:b]), so every chunk
    still decodes on its own with decode_block.
    """

    def __init__(self, rng, inten=None):
        rng = np.ascontiguousarray(rng, dtype=np.uint16)
        self.rows, self.width = rng.shape
        self._lo_h, self._hi_h, self._lo_v, self._hi_v = self._planes16(rng)
        self._i_h = self._i_v = None
        if inten is not None:
            inten = np.ascontiguousarray(inten, dtype=np.uint8)
            if inten.shape != rng.shape:
                raise ValueError("range and intensity images differ in size")
            h, v = self._predict(inten)
            self._i_h = np.ascontiguousarray(_zigzag(h, 8).T)
            self._i_v = np.ascontiguousarray(_zigzag(v, 8).T)

    @staticmethod
    def _predict(a):
        """Residuals of a from its left neighbour (h) and from the pixel above (v).

        Column 0 of h is never used: a chunk always starts with a v column.
        Unsigned wrap-around is intended, as in _residual.
        """
        h = a.copy()
        h[:, 1:] -= a[:, :-1]
        v = a.copy()
        v[1:, :] -= a[:-1, :]
        return h, v

    def _planes16(self, rng):
        h, v = self._predict(rng)
        zh = _zigzag(h, 16).T  # (width, rows): column-major byte order
        zv = _zigzag(v, 16).T
        return (np.ascontiguousarray(zh & 0xFF).astype(np.uint8),
                np.ascontiguousarray(zh >> 8).astype(np.uint8),
                np.ascontiguousarray(zv & 0xFF).astype(np.uint8),
                np.ascontiguousarray(zv >> 8).astype(np.uint8))

    def raw(self, a, b):
        """Uncompressed block bytes for columns a..b-1, as encode_block builds them."""
        if not 0 <= a < b <= self.width:
            raise ValueError("column span %d..%d outside 0..%d" % (a, b, self.width))
        parts = [self._lo_v[a].tobytes(), self._lo_h[a + 1:b].tobytes(),
                 self._hi_v[a].tobytes(), self._hi_h[a + 1:b].tobytes()]
        if self._i_h is not None:
            parts += [self._i_v[a].tobytes(), self._i_h[a + 1:b].tobytes()]
        return b"".join(parts)

    def raw_size(self, n_cols):
        return self.rows * n_cols * (3 if self._i_h is not None else 2)

    def encode(self, a, b, codec=wire.CODEC_ZLIB, level=1):
        """Same result as encode_block(rng[:, a:b], inten[:, a:b], codec, level)."""
        return _pack(self.raw(a, b), codec, level)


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
