# Branch `testing_parallelism`: faster sender encoding

This branch makes the robot-side sender encode each LiDAR frame faster and
stops the encoding from blocking the ROS node. The wire format is unchanged,
so a receiver from `main` and a sender from this branch (or the other way
round) still work together.

Three changes, all on the sender side:

1. **Adaptive chunk size**: chunks are sized so they fit in one datagram the first time.
2. **Whole-frame preparation**: prediction and byte planes are computed once per frame, not once per chunk.
3. **Encoder thread**: `submit()` returns immediately and a worker thread does the encoding.

## Results

Full-quality level (`1:4:1:360`), zlib, 15 % FEC, synthetic scene, measured on
an 8-core laptop. A 10 Hz sensor gives each frame 100 ms.

| Sensor | Encode on `main` | This branch | Packets per frame | Chunk splits per frame |
|---|---|---|---|---|
| 64 × 1024 | 79 ms | **26 ms** | 148 → 132 | 64 → 0 |
| 128 × 1024 | 240 ms | **60 ms** | 295 → 295 | 192 → 0 |
| 128 × 2048 | 475 ms | **119 ms** | 589 → 473 | 384 → 1 |

Bytes on the wire stay the same or get slightly smaller. 128 × 1024 at full
quality now fits in a 100 ms frame period; 128 × 2048 at full quality still
does not, but the lower quality levels do.

Real Ouster data compresses differently from the synthetic scene, and the
robot's CPU may be slower, so check `encode … ms` in the sender's log (below)
on the robot itself.

## 1. Adaptive chunk size (`pcstream_core/packetizer.py`)

**Problem.** A frame is cut into chunks of `chunk_cols` columns (default 16),
and each chunk must fit in one datagram (`max_datagram`, 1150 bytes). With 64
or 128 beams a 16-column chunk is too big even after compression, so
`_encode_span` split it in half and compressed again, often twice. Most
chunks were compressed three times (16 → 8 → 4 columns).

**Change.** `FrameEncoder` remembers how many compressed bytes per column the
previous frame needed (the 90th percentile over its chunks) and picks this
frame's chunk width from that:

```
chunk width = clamp(max_payload × 0.9 / bytes_per_column, 1, chunk_cols)
```

- `chunk_cols` is now the **largest** chunk width, not the fixed width.
- The split-in-half fallback is still there for chunks that are bigger than
  the estimate, so no datagram can exceed `max_datagram`.
- The estimate is dropped when the image size or the intensity setting
  changes; the next frame then starts again from `chunk_cols`.
- The first frame after start-up still splits, because there is no estimate yet.

New `FrameEncoder` arguments: `adaptive_chunks=True`, `fill_fraction=0.9`,
`size_quantile=90.0`. New attributes: `chunk_cols_now` (width used for the
last frame) and `splits` (total number of splits).

## 2. Whole-frame preparation (`pcstream_core/codec.py`)

**Problem.** `encode_block` predicts each pixel from its neighbour, applies
the zigzag mapping and splits the result into byte planes for every chunk
separately. That is many small NumPy calls per frame (about 0.3 ms per
chunk), mostly per-call overhead.

**Change.** New class `codec.FramePlanes(rng, inten)` does this work once for
the whole (already column-selected) frame. It keeps two predictions of every
pixel as column-major byte planes:

- **H**: residual from the left neighbour, used for all but a chunk's first column;
- **V**: residual from the pixel above, used for a chunk's first column.

`FramePlanes.encode(a, b, codec, level)` then only joins a few contiguous byte
slices and compresses them. Its output is **byte-identical** to
`encode_block(rng[:, a:b], inten[:, a:b], codec, level)`, so every chunk still
decodes on its own with the unchanged `decode_block`. `encode_block` itself is
unchanged; its compress-or-raw tail moved into a shared helper `_pack()`.

## 3. Encoder thread (`pcstream_core/endpoints.py`, `SenderEndpoint`)

**Problem.** `submit()` encoded the frame in the caller's thread. In the
sender node that caller is the ROS image callback, so while a frame was being
encoded the node could not receive images or run its stats timer.

**Change.** With `encode_thread=True` (the default):

```
ROS image callback ─► submit(range, intensity, stamp)
                        • frames_in / fps_div skip check (unchanged)
                        • store as the latest input, wake the encoder ─► return
encoder thread      ─► take the latest input
                        • read the current quality level and FEC %
                        • encode (changes 1 and 2) and record encode time
                        • put the packets in _pending ─► pacer thread (unchanged)
```

- **Newest frame wins.** If a frame is still waiting for the encoder when a
  newer one is submitted, the older one is dropped and counted in
  `frames_superseded`. If encoded packets are still waiting for the pacer,
  they are replaced as before (`frames_replaced`). Under overload the sender
  always sends the newest scan and never builds a backlog.
- **The quality level is read at encode time.** The `fps_div` skip decision
  is still made in `submit()`.
- **`submit()` keeps a reference to the arrays.** The caller must not modify
  them afterwards. The node is safe because every ROS message produces new arrays.
- **Errors.** An encoding `ValueError` no longer reaches the caller. It is
  counted in `encode_errors`, kept in `last_encode_error`, and logged by the
  node's stats timer. With `encode_thread=False` the old behaviour returns:
  encoding runs inside `submit()` and errors raise.
- The pacer and feedback threads, rate control and packet format are unchanged.

**Threads and Python's GIL.** Only one thread runs Python code at a time.
The encoder thread does not make the encoding itself faster; changes 1 and 2
do that. What the thread buys is that the ROS callbacks keep running during
an encode, and zlib releases the GIL while it compresses, so other threads get
time slices then.

## New parameters (`sender/pcstream_sender/config/sender.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `chunk_cols` | `16` | Now the **maximum** columns per chunk |
| `adaptive_chunks` | `true` | Size chunks from the previous frame (change 1). `false` = always `chunk_cols`, split if needed (old behaviour) |
| `encode_thread` | `true` | Encode in a worker thread (change 3). `false` = encode inside the image callback (old behaviour) |

## New statistics

On `pcstream/sender_stats` (JSON) and in `SenderEndpoint.stats()`:

| Field | Meaning |
|---|---|
| `encode_ms` | Smoothed encode time per frame |
| `chunk_cols` | Chunk width used for the last frame |
| `chunk_splits` | Total chunks split because they did not fit |
| `frames_superseded` | Frames dropped because a newer one arrived before encoding started |
| `encode_errors` | Frames that failed to encode in the encoder thread |

The sender's log line every 5 s now ends with, for example:

```
... fec 0%  encode 26 ms  chunk 9 cols  superseded 3
```

`superseded` only appears when it is non-zero. If `encode` is close to or above
the frame period (100 ms at 10 Hz) or `superseded` keeps growing, the robot
cannot encode at the current quality: lower the top quality level of the
`ladder`, or use fewer columns.

## Tests

New tests:

- `src/common/pcstream_core/test/test_codec.py`
  - `test_frame_planes_match_encode_block`: byte equality with
    `encode_block` on scene and random data, with and without intensity,
    for raw and zlib, and for spans at the start, middle and end of the frame
  - `test_frame_planes_rejects_bad_span_and_shape`
- `src/common/pcstream_core/test/test_reassembly.py`
  - `test_adaptive_chunks_stop_splitting_and_stay_lossless` (64 and 128 beams)
  - `test_adaptive_chunks_reset_when_the_image_size_changes`
- `src/common/pcstream_core/test/test_encode_thread.py`
  - frame arrives bit-exact, with and without the encoder thread
  - `submit()` does not block, the newest frame wins and older ones are superseded
  - an encoding error is counted, not raised

Run the core tests:

```bash
PYTHONPATH=src/common/pcstream_core python3 -m pytest -q src/common/pcstream_core/test
```

All core tests pass on this branch.

### Known test issues (also on `main`)

- **`conftest.py` and `pytest.ini` point at `common/pcstream_core`**, but the
  package now lives under `src/common/`. That is why `./run_tests.sh` fails to
  import `pcstream_core`; set `PYTHONPATH` as above. Likewise,
  `tests/test_nodes_smoke.py` still looks for the receiver under `receiver/`
  instead of `src/receiver/`.
- **The two loss tests in `tests/test_end_to_end.py` depend on timing.** Run
  five times each on the same laptop, both tests passed in 0 of 5 runs on
  `main` and in 3 of 5 runs on this branch; the remaining failures were in
  `test_fec_restores_most_frames_under_random_loss`.

### Checked on ROS 2 Humble

`fake_sender.launch.py` (32 × 1024 synthetic sensor) feeding the two-LiDAR
`receiver.launch.py`: frames arrived complete (100 % of chunks) at about
9 frames/s on `/os_a`, with `encode 5 ms` in the sender's log.

## Files changed

| File | Change |
|---|---|
| `src/common/pcstream_core/pcstream_core/codec.py` | `FramePlanes`, shared `_pack()` |
| `src/common/pcstream_core/pcstream_core/packetizer.py` | Adaptive chunk width, encoding through `FramePlanes` |
| `src/common/pcstream_core/pcstream_core/endpoints.py` | Encoder thread, new statistics, `adaptive_chunks` / `encode_thread` arguments |
| `sender/pcstream_sender/pcstream_sender/sender_node.py` | New parameters, extended log line, encode-error warning |
| `sender/pcstream_sender/config/sender.yaml` | `adaptive_chunks`, `encode_thread` |
| `src/common/pcstream_core/test/*` | New tests (above) |
