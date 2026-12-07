"""Interleaved XOR forward error correction over the chunk bodies of one frame.

With R repair packets, repair j is the XOR of all chunk bodies whose index i
satisfies i % R == j (shorter bodies are zero-padded). Each group can rebuild
one missing chunk, so the scheme survives any single loss per group and any
burst of up to R consecutive chunks.
"""
from __future__ import annotations

import numpy as np

from . import wire


def groups_for(n_chunks, percent):
    """Number of repair packets for a frame of n_chunks at the given overhead."""
    if percent <= 0 or n_chunks < 2:
        return 0
    return int(min(255, max(1, -(-n_chunks * percent // 100))))


def _xor(blobs):
    size = max(len(b) for b in blobs)
    acc = np.zeros(size, dtype=np.uint8)
    for b in blobs:
        acc[:len(b)] ^= np.frombuffer(b, dtype=np.uint8)
    return acc.tobytes()


def make_repairs(bodies, n_groups):
    """bodies: list of chunk bodies in chunk order. Returns n_groups repair blobs."""
    out = []
    for j in range(n_groups):
        members = bodies[j::n_groups]
        out.append(_xor(members) if members else b"")
    return out


def recover(bodies, n_chunks, repairs, n_groups):
    """Rebuild missing chunk bodies.

    bodies:  dict chunk_idx -> body (received)
    repairs: dict group_idx -> repair blob (received)
    Returns dict chunk_idx -> recovered body.
    """
    out = {}
    if n_groups <= 0:
        return out
    for j, rep in repairs.items():
        if j >= n_groups:
            continue
        members = range(j, n_chunks, n_groups)
        missing = [i for i in members if i not in bodies]
        if len(missing) != 1:
            continue
        blob = _xor([rep] + [bodies[i] for i in members if i in bodies])
        try:
            hdr, _ = wire.unpack_body(blob)
        except ValueError:
            continue
        out[missing[0]] = blob[:wire.BODY.size + hdr.payload_len]
    return out
