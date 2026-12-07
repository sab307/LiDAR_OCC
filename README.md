# rr100_pcstream — live LiDAR point clouds over 5G/LTE (option A: UDP inside WireGuard)

Sends an Ouster scan from the robot to the operator as a compressed **range
image** in small, independent UDP datagrams, and rebuilds a `PointCloud2` on
the other side. No retransmissions; a lost packet costs a thin wedge of one
scan. A delay-based controller lowers quality before the cellular queue
builds up.

The two machines share **no ROS traffic at all**. Only UDP datagrams defined
in this repository cross the link, so the robot can run Foxy while the
operator runs Jazzy.

## Status: what has been tested and what has not

| Part | State |
|---|---|
| Core library (`pcstream_core`): wire format, codec, FEC, reassembly, geometry, rate control | 59 automated tests pass (Python 3.13, numpy 2.5). Source checked to need Python 3.7+ only, so 3.8 (Foxy) is fine |
| xyz lookup table | Agrees with `ouster-sdk` 2.0.0 `XYZLut` to 2 µm on the synthetic sensor geometry |
| UDP path, pacing, feedback, adaptation | Tested end to end on loopback through a loss / delay / bottleneck proxy |
| ROS node logic | Smoke-tested against a stand-in `rclpy` (`tests/fake_ros`) |
| **ROS nodes on real Foxy / Humble / Jazzy** | **Not run.** No ROS installation was available when this was written |
| **Dockerfile, docker-compose** | **Not built.** Starting points only |
| **Real sensor, real WireGuard, real 5G/LTE** | **Not run** |

So the protocol and its logic are verified; the ROS glue is thin but
unproven. Section 8 gives the order in which to prove it on your machines.

All bitrates in this file come from a **synthetic** scene (`synth.py`: a room,
two pillars, a moving ball, 8 mm range noise, 1.5 % dropouts). Real scans will
compress differently. Measure on your own data before quoting numbers.

---

## 1. Quick start without ROS (2 minutes)

Needs Python 3 with `numpy` and `pytest`. `pyyaml` and `ouster-sdk` are
optional; the tests that use them are skipped when they are missing.

```bash
./run_tests.sh                                   # all tests, about 40 s
python3 tools/loopback_demo.py                   # clean link
python3 tools/loopback_demo.py --loss 0.02 --level 0 --no-fec-auto
python3 tools/loopback_demo.py --loss 0.02 --level 0 --fec 15
python3 tools/loopback_demo.py --rate 1.5 --delay 30 --seconds 30
```

The demo runs synthetic sensor → sender → impairment proxy → receiver in one
process and prints the sender's state once per second, then a summary.

## 2. Repository layout

```
rr100_pcstream/
├── common/pcstream_core/          shared, ROS-independent core (install on BOTH machines)
│   ├── pcstream_core/
│   │   ├── wire.py                datagram headers, pack/unpack
│   │   ├── codec.py               lossless coding of one chunk
│   │   ├── fec.py                 interleaved XOR repair packets
│   │   ├── packetizer.py          frame -> chunks; the quality ladder
│   │   ├── reassembly.py          chunks -> frame; deadline, hole fill
│   │   ├── geometry.py            Ouster metadata -> lookup table -> xyz
│   │   ├── ratecontrol.py         delay-based controller, level selector
│   │   ├── endpoints.py           UDP sockets, pacer, feedback (no ROS)
│   │   ├── rosconv.py             Image <-> numpy helpers (no ROS import)
│   │   ├── synth.py               synthetic sensor and scene
│   │   ├── impair.py              UDP loss/delay/bottleneck proxy for tests
│   │   └── harness.py             sensor -> sender -> proxy -> receiver rig
│   └── test/                      unit tests
├── sender/pcstream_sender/        ROBOT side   (Foxy / Humble / Jazzy)
│   ├── pcstream_sender/sender_node.py
│   ├── pcstream_sender/fake_ouster_node.py      synthetic sensor as ROS topics
│   ├── launch/sender.launch.py, fake_sender.launch.py
│   └── config/sender.yaml
├── receiver/pcstream_receiver/    OPERATOR side (Humble / Jazzy)
│   ├── pcstream_receiver/receiver_node.py
│   ├── launch/receiver.launch.py
│   └── config/receiver.yaml
├── tests/                         end-to-end tests, node smoke test, fake rclpy
├── tools/loopback_demo.py         the demo from section 1
├── tools/netem.sh                 tc/netem profiles for a real interface
├── docker/                        Dockerfile, compose file (unbuilt)
├── wireguard/                     example wg0.conf for both sides
├── run_tests.sh, pytest.ini, conftest.py
```

Why three packages and not two: both sides must agree byte for byte on the
wire format and the codec. Keeping that code once, in `pcstream_core`, makes
disagreement impossible. The robot workspace gets `common/` + `sender/`, the
operator workspace gets `common/` + `receiver/`. `pcstream_core` has no ROS
dependency apart from being packaged as `ament_python` so `colcon` builds it.

## 3. The pipeline

```
ROBOT                                                    OPERATOR
ouster-ros                                               RViz / your nodes
  /ouster/range_image  (mono16, 4 mm)                      ▲ pcstream/points (PointCloud2)
  /ouster/signal_image (mono16)                            │
  /ouster/metadata     (JSON string)                       │
        │                                                  │
        ▼                                                  │
  sender_node ── SenderEndpoint                  ReceiverEndpoint ── receiver_node
   1 pick ladder level (columns, mm, fps, crop)   6 collect chunks per frame
   2 cut into chunks of 16 columns                7 repair with FEC
   3 delta + zigzag + zlib per chunk              8 publish on completion or deadline
   4 add FEC packets (optional)                   9 fill holes from last frame (marked stale)
   5 pace datagrams over 60 ms                   10 range x lookup table -> xyz
        │                                                  ▲
        └──────── DATA / FEC / META over UDP in WireGuard ─┘
        ◄─────────────── FEEDBACK every 100 ms ────────────
```

## 4. How each part works

### 4.1 Input: what ouster-ros publishes

Read from the ouster-ros `ros2` branch (`image_processor.h`, last commit
24 Sep 2026). Check these again if you run an older driver, the Foxy branch
in particular:

- `range_image` is `mono16`, **destaggered**, and its unit is **4 mm**:
  the driver computes `(range_mm + 2) >> 2` and writes 0 when the result
  exceeds 65535 (beyond about 262 m). 0 also means "no return".
- `signal_image` is `mono16`, scaled by the driver's auto-exposure.
  The sender keeps the top 8 bits (`intensity_shift: 8`).
- `metadata` is a latched `std_msgs/String` holding the sensor's JSON.
- The driver's own cloud is in frame `os_lidar` by default on ROS 2. The
  receiver reproduces that; `apply_lidar_to_sensor: true` gives `os_sensor`.

Consequence for the earlier design note "quantize to 16 bits at 1 mm": the
driver has already quantized to 4 mm, which is below the sensor's range
noise. The best level therefore sends the image values unchanged.

If your driver's unit differs, set `range_unit_in_mm`. If it publishes
staggered images, set `destaggered: false`; the flag travels in every packet
and the receiver builds the matching lookup table.

### 4.2 Chunks and the codec (`packetizer.py`, `codec.py`)

The selected columns are cut into chunks of `chunk_cols` (16) columns × all
beams. Each chunk is coded on its own:

1. **Prediction.** Each pixel is predicted by its left neighbour (the same
   beam, previous column). The first column is predicted from the pixel
   above. The residual is taken modulo 2¹⁶, so the step is exactly
   reversible.
2. **Zigzag.** Residuals −1, +1, −2, … become 1, 2, 3, …, so small values of
   either sign have a zero high byte.
3. **Byte planes.** All low bytes first, then all high bytes, then the
   intensity residuals. The high-byte plane is mostly zeros and compresses
   to almost nothing.
4. **zlib level 1.** `lz4` is supported when `python3-lz4` is installed on
   both sides. If the compressed block is not smaller, the block is sent raw,
   so a chunk never exceeds `rows × cols × 3` bytes.

If a coded chunk is larger than the payload budget it is split in half,
repeatedly if needed. A single raw column of 32 beams is 96 bytes, so the
split always terminates. The test `test_every_datagram_fits_the_budget`
feeds incompressible noise and checks every datagram.

The coding is lossless. The only loss is the optional requantisation from
4 mm to a coarser unit on lower ladder levels (error ≤ half the unit).

### 4.3 Wire format (`wire.py`)

Network byte order, no padding. Every datagram starts with `COMMON`.

`COMMON`, 12 bytes:

| Field | Bytes | Meaning |
|---|---|---|
| magic | 2 | `PC` |
| version | 1 | 1 |
| type | 1 | 1 DATA, 2 FEC, 3 FEEDBACK, 4 META |
| seq | 4 | per-sender packet counter, all types; used for loss |
| send_ts_us | 4 | sender's monotonic clock, µs, wraps every 71 min; used for delay trend |

`FRAME`, 21 bytes, in DATA and FEC:

| Field | Bytes | Meaning |
|---|---|---|
| frame_id | 2 | wraps; "newer" is decided modulo 2¹⁶ |
| sensor_ts_ns | 8 | stamp of the source image |
| chunk_idx | 2 | DATA: chunk number. FEC: repair group number |
| chunk_count | 2 | data chunks in this frame |
| fec_groups | 1 | repair packets in this frame, 0 = none |
| flags | 1 | bit 0 destaggered, bit 1 intensity present |
| rows | 1 | beams |
| width_full | 2 | columns of the full image |
| col_step | 1 | 1, 2, 4: every n-th column is sent |
| range_unit_mm | 1 | unit of the transmitted range values |

Chunk `BODY`, 6 bytes + payload:

| Field | Bytes | Meaning |
|---|---|---|
| payload_len | 2 | lets FEC recover the true length after zero padding |
| col_start | 2 | first column of the chunk |
| n_cols | 1 | columns in the chunk; column k is `(col_start + k·col_step) mod width_full` |
| codec | 1 | 0 raw, 1 zlib, 2 lz4 |
| payload | n | the coded block |

So a DATA datagram carries 39 bytes of our headers. Every chunk repeats the
frame-level fields on purpose: any single datagram can be placed and decoded
without having seen another one.

`FEEDBACK` (receiver → sender, 32 bytes after `COMMON`): highest sequence
seen, cumulative count, packets expected and received in the interval,
minimum and mean relative one-way delay in the interval, an echo of the last
send timestamp plus the hold time (gives round-trip time), frames finished
and frames complete in the interval.

`META` (sender → receiver, once per second): CRC, part index, part count and
a slice of the zlib-compressed compact metadata (304 bytes for the synthetic
32-beam sensor, so one part).

### 4.4 MTU

```
path MTU assumed on cellular                 1280
- outer IPv4 + UDP + WireGuard                -60   (80 with outer IPv6)
= WireGuard interface MTU                     1220  (set this in wg0.conf)
- inner IPv4 + UDP                            -28
= largest UDP payload that never fragments    1192
max_datagram (default, with margin)           1150
- our headers                                 -39
= room for a coded chunk                      1111
```

The sockets set the don't-fragment option on Linux. An oversized datagram
then fails with `EMSGSIZE`, is counted in `oversize_errors`, and the sender
logs a warning, instead of being fragmented silently. If you see that
counter rise, lower `max_datagram`.

`wire_overhead` (88) is only used for bitrate accounting: the controller
reasons about bits on the radio link, not about payload bytes.

### 4.5 Pacing (`SenderEndpoint._pacer_loop`)

A frame's datagrams are spread evenly over `pace_fraction` (0.6) of the frame
period, so 64 packets leave over 60 ms, not in one burst. A burst would fill
the bearer queue every 100 ms and make the delay measurement useless.

Only one frame waits for the pacer. If a new frame arrives while the previous
one has not started, the older one is replaced (`frames_replaced`). The
latest frame wins on the sender too.

### 4.6 Receiver timing (`reassembly.py`)

One frame is assembled at a time. It is finished by whichever comes first:

1. all data chunks are present;
2. a packet of a newer frame arrives;
3. `deadline_ms` (120) has passed since the frame's first packet.

Packets of frames older than the last finished one are counted as
`late_packets` and dropped. Nothing ever waits for a retransmission.

The receiver keeps one full-size range image and an age counter per column.
A finished frame overwrites the columns it brought and sets their age to 0.
With `hole_fill: true`, columns that are missing but were received at most
`max_stale_frames` (2) frames ago are published from the stored image.

Every published point carries a `stale` field: 0 means measured in this
frame, n means n frames old. Filter on `stale == 0` for anything
safety-relevant. Stale points are in the pose of the frame that measured
them; the code does **not** correct them for robot motion.

Malformed input (short packets, corrupt payloads, unknown codecs) is counted
in `bad_packets` and ignored; `test_garbage_does_not_crash` covers it.

### 4.7 FEC (`fec.py`)

With R repair packets, repair j is the XOR of all chunk bodies with
`index mod R == j`, shorter bodies zero-padded. One group can rebuild one
missing chunk. Because neighbours fall into different groups, a burst of up
to R consecutive lost chunks is fully repairable.

- `fec_percent: 15` on a 64-chunk frame gives 10 repair packets.
- `fec_auto: true` turns 15 % on while the smoothed loss exceeds 1 %.
- Repair packets are sent after the data, so a repaired frame completes at
  the newer-frame or deadline trigger.
- Two losses in one group cannot be repaired; the frame then has a wedge.

### 4.8 Feedback and rate control (`ratecontrol.py`, `endpoints.py`)

**Measurement.** The receiver subtracts each packet's `send_ts_us` from its
own monotonic clock. The two clocks are unrelated, so the result is the true
one-way delay plus an unknown constant. The sender keeps the minimum of the
reported values over 30 s as the baseline and uses
`queue delay = mean delay − baseline`. The constant cancels; **no clock
synchronisation is needed**. Slow clock drift is absorbed by the 30 s window.

**Controller** (`DelayController`, one decision per feedback report):

| Condition | Action |
|---|---|
| smoothed loss > 5 % | target = 0.7 × min(target, sending rate) |
| queue delay > 60 ms and not falling | target = 0.85 × min(target, sending rate) |
| queue delay < 20 ms | target = target × 1.03 + 50 kbit/s |
| otherwise | hold |
| no feedback for 0.5 s | halve the target, again every 0.5 s |

Two guards stop it from cutting repeatedly while an existing backlog
drains: at most one cut per 200 ms, and no cut while the queue delay is
falling. Loss is judged on a running average, so one bad 100 ms interval on
a radio link does not count as congestion. The target is capped at 4× the
current sending rate so it cannot run far ahead of what is actually sent.

This is a small AIMD controller in the spirit of SCReAM and GCC, not an
implementation of either. `on_feedback(now, feedback, sending_bps) →
target_bps` is the seam where your SCReAM code can replace it.

**Ladder** (`LevelSelector`). The target bitrate is mapped to a level:

| Level | Columns | Range unit | Frame rate | Azimuth | Packets/frame | Mbit/s on the wire |
|---|---|---|---|---|---|---|
| 0 | all | 4 mm | 10 Hz | 360° | 64 | 4.39 |
| 1 | all | 10 mm | 10 Hz | 360° | 64 | 4.14 |
| 2 | all | 10 mm | 10 Hz | 240° | 43 | 2.75 |
| 3 | every 2nd | 10 mm | 10 Hz | 240° | 22 | 1.41 |
| 4 | every 2nd | 10 mm | 10 Hz | 180° | 16 | 1.05 |
| 5 | every 4th | 10 mm | 10 Hz | 180° | 8 | 0.55 |
| 6 | every 4th | 10 mm | 5 Hz | 180° | 8 | 0.27 |

(Synthetic scene, 1024 × 32, including 88 bytes of IP/UDP/WireGuard overhead
per packet.) Note that coarser quantisation saved only 6 % here; cropping and
column decimation do the real work. The order follows the earlier
discussion: quantisation, rear crop, columns, frame rate last.

- Stepping **down** is immediate and can skip levels.
- Stepping **up** is one level at a time, after 1 s without a switch, and
  only if the next level's estimated rate fits within 85 % of the target.
- A step up that has to be undone within 3 s marks that level as blocked for
  4 s, then 8 s, 16 s, up to 30 s. Climbing back to the last good level is
  not slowed.
- The sender starts at `start_level` (3) and climbs, so a weak link is not
  flooded in the first second.
- `fixed_level: n` pins a level and disables adaptation.

Set your own ladder with
`ladder: "col_step:range_unit_mm:fps_div:crop_deg, ..."`, best level first.
`col_step` must divide the image width.

`crop_center_deg: 0` centres the crop on the middle image column, which is
the sensor's front (+x of `os_sensor`). Change it if the sensor is mounted
rotated.

### 4.9 Geometry (`geometry.py`)

The sender extracts a compact summary from the Ouster JSON (both the nested
and the older flat layout are accepted): beam altitude and azimuth angles,
`beam_to_lidar_transform`, `lidar_to_sensor_transform`,
`pixel_shift_by_row`, rows, columns. That summary is what crosses the link.

The receiver precomputes, per pixel, a unit direction and an offset
following Ouster's published formula, then each frame is
`xyz = range × direction + offset`. For destaggered images each row of the
table is rotated by that row's pixel shift.

`test_lut_matches_ouster_sdk` compares the table with the vendor's `XYZLut`
(maximum difference 2 µm). It runs only when `ouster-sdk` is installed.

Published cloud: unorganised (`height = 1`), 20 bytes per point, fields
`x y z intensity` (float32), `ring` (uint16), `stale` (uint8). No-return
pixels are omitted.

## 5. Install on the two machines

### Robot (Foxy, Humble or Jazzy)

```bash
mkdir -p ~/pcstream_ws/src && cd ~/pcstream_ws/src
cp -r <this repo>/common/pcstream_core <this repo>/sender/pcstream_sender .
cd .. && source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install && source install/setup.bash

ros2 launch pcstream_sender sender.launch.py dest_host:=10.8.0.2
```

### Operator PC (Humble or Jazzy)

```bash
mkdir -p ~/pcstream_ws/src && cd ~/pcstream_ws/src
cp -r <this repo>/common/pcstream_core <this repo>/receiver/pcstream_receiver .
cd .. && source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install && source install/setup.bash

ros2 launch pcstream_receiver receiver.launch.py
rviz2      # fixed frame os_lidar, add PointCloud2 on /pcstream/points
```

Both need `python3-numpy`. Nothing else beyond a base ROS install.

### WireGuard

Example configs are in `wireguard/`. The points that matter here:

- `MTU = 1220` on both ends (1200 if the outer packets use IPv6).
- `PersistentKeepalive = 25` on the robot, which sits behind carrier NAT.
- The receiver answers to whatever address the data came from, so only the
  robot needs to know the operator's address.
- Set `allowed_sender` and `bind_host` to the tunnel addresses so the
  receiver ignores everything that does not come through the tunnel.

The repository does nothing WireGuard-specific. Any IP path works, which is
what makes local testing possible.

### Parameters

Every parameter is listed with a comment in
`sender/pcstream_sender/config/sender.yaml` and
`receiver/pcstream_receiver/config/receiver.yaml`. A test checks that those
files list exactly the parameters the nodes declare, with matching types.
Keep floats as floats (`300000.0`): Jazzy rejects a type mismatch.

Both nodes publish their counters as JSON once per second on
`pcstream/sender_stats` and `pcstream/receiver_stats` and log a one-line
summary every 5 s.

## 6. Tests

`./run_tests.sh` runs all of these (no ROS, no root):

| File | What it proves |
|---|---|
| `test_wire.py` | header sizes, round trips, foreign packets rejected, frame-id wrap |
| `test_codec.py` | bit-exact round trip on random, edge and scene data; raw fallback; malformed input raises cleanly |
| `test_fec.py` | any single loss and any burst ≤ R repaired; two losses in a group are not invented |
| `test_reassembly.py` | every datagram fits the budget; a lost chunk is exactly a 16-column wedge; hole fill and its ageing; FEC repair; newer frame finishes the old one; crop and decimation send the right columns; garbage is survived |
| `test_geometry.py` | metadata layouts; lookup table against the closed form and against ouster-sdk; image conversion |
| `test_ratecontrol.py` | growth, delay cuts before loss, clock offset ignored, drain guard, loss handling, feedback timeout, level selection and probe back-off |
| `tests/test_end_to_end.py` | real UDP on loopback: clean link bit-exact; 2 % loss costs wedges, not frames; FEC restores frames; a 1.5 Mbit/s bottleneck forces a step down and quality returns afterwards; blackout halves the target; foreign sender ignored |
| `tests/test_nodes_smoke.py` | fake sensor → sender node → UDP → receiver node → PointCloud2 with a stand-in `rclpy`; config files match declared parameters |

### Results on the synthetic scene

From `tools/loopback_demo.py`, 10 s each unless noted, on a 2-core cloud VM:

| Run | Frames complete | Chunks delivered | Notes |
|---|---|---|---|
| clean, level 0 | 100 / 100 | 100 % | bit-exact, 4.39 Mbit/s |
| 2 % random loss, no FEC | 19 / 100 | 97.9 % | all 100 frames published, each with small wedges |
| 2 % random loss, FEC 15 % | 90 / 100 | 99.7 % | 118 chunks rebuilt, 5.12 Mbit/s |
| 3 % loss in bursts of 4, FEC 15 % | 92 / 100 | 99.5 % | 144 chunks rebuilt |
| 1.5 Mbit/s bottleneck, 30 ms delay, 30 s, adaptive | 291 / 300 | 98.5 % | settles on level 3 (1.41 Mbit/s); queue delay about 15 ms between probes |

CPU cost per frame at level 0 in this pure-Python implementation: about 3 ms
to encode; about 10 ms for encode + decode + building the cloud together.

## 7. Testing with impairments on real interfaces

`tools/netem.sh` wraps `tc netem` (root needed) with three profiles and a
custom mode. Run it on the sending machine, on the interface the stream
leaves through:

```bash
sudo tools/netem.sh wg0 poor      # 80 ms ± 30, 2 % loss, 2 Mbit/s
sudo tools/netem.sh wg0 show
sudo tools/netem.sh wg0 clear
```

The profiles are starting points for experiments, not measurements of a real
network.

## 8. Proving it on real ROS, in order

Each step isolates one unknown.

1. **One machine, one distro, no sensor.** Build all three packages, then
   `ros2 launch pcstream_receiver receiver.launch.py` and
   `ros2 launch pcstream_sender fake_sender.launch.py` (it defaults to
   `dest_host:=127.0.0.1`). Expect the receiver to log about 10 frames/s and
   RViz to show a room with two pillars and a moving ball. This is the step
   that tests the ROS glue I could not run.
2. **Repeat on each distro you use**, Foxy for the sender in particular.
3. **Two machines over WireGuard, still the fake sensor.** Check
   `oversize_errors` stays 0 and the round-trip time in the sender stats is
   plausible.
4. **Add `tools/netem.sh`** and watch the level, target and queue delay in
   the sender log.
5. **Real sensor.** Compare `/pcstream/points` with `/ouster/points` in RViz
   on a static scene; they should coincide. If they are rotated or mirrored,
   check `destaggered` and `apply_lidar_to_sensor`.
6. **Real 5G/LTE.**

The Docker files automate step 1 across two distros (Foxy sender, Jazzy
receiver) but have not been built; expect to fix small things.

## 9. Known limitations

- **Python.** At 10 Hz the per-frame cost is small, but the pacer's timing
  depends on the Python scheduler. Under heavy CPU load on the robot,
  inter-packet gaps will be uneven. A C++ sender is the fix if that shows up.
- **Probing costs quality.** The ladder is coarse (levels differ by up to
  2×). When the link sits between two levels, each failed probe upward
  causes a delay spike of 100–250 ms and a few seconds at a lower level
  before the back-off holds it steady. A finer ladder makes probes cheaper.
- **Not coupled to the video stream.** Your WebRTC video runs its own
  controller on the same bearer. `max_bitrate` is the only way to reserve
  room for it today.
- **Stale points are not motion-compensated** (section 4.6).
- **One sender per receiver port.** A second robot needs a second receiver
  node on another port.
- **No authentication of its own.** It relies on WireGuard plus
  `allowed_sender`.
- **XOR FEC** repairs one loss per group. Reed-Solomon would repair any R
  losses for the same overhead.
- **Dual returns, reflectivity, near-IR** are not sent.
- **`stamp_source: sensor`** puts the robot's clock into the header. TF
  lookups on the operator fail unless both clocks are synchronised; the
  default `receive` avoids that.
- `package.xml` has `license: TODO` and a placeholder e-mail.

## 10. Troubleshooting

| Symptom | Likely cause |
|---|---|
| Receiver logs "frames arrive but no sensor metadata yet" | Sender never got `/ouster/metadata`. Check the topic, or set `metadata_file` on either side |
| Sender logs "no sensor metadata yet" | Same, seen from the robot |
| Nothing arrives | Firewall on UDP 47000; wrong `dest_host`; `allowed_sender` set to the wrong address |
| `oversize_errors` rises | Path MTU is smaller than assumed. Lower `max_datagram` and the WireGuard MTU |
| Cloud looks sheared, beams offset sideways | `destaggered` does not match the images |
| Cloud is rotated 180° against TF | Frame mismatch: switch `apply_lidar_to_sensor` or `frame_id` |
| RViz shows nothing but the topic has data | Fixed frame is not `os_lidar`, or no TF to it on the operator side |
| Level stays low on a good link | `max_bitrate` too low, or a blocked level in back-off; check `target_bps` in the stats |
| "range and intensity stamps differ" | The two images do not share a stamp; raise `sync_slop_ms` or set `use_intensity: false` |
| Parameter type error at launch on Jazzy | An integer was written where the node declares a float, or the reverse |
