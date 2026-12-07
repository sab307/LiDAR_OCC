#!/usr/bin/env python3
"""Run the whole link on one machine without ROS and print what happened.

    python3 tools/loopback_demo.py                         # clean link
    python3 tools/loopback_demo.py --loss 0.02             # 2 % random loss
    python3 tools/loopback_demo.py --loss 0.02 --fec 15    # ... with FEC
    python3 tools/loopback_demo.py --rate 1.5 --delay 30   # 1.5 Mbit/s bottleneck
    python3 tools/loopback_demo.py --level 0               # pin a ladder level

synthetic sensor -> SenderEndpoint -> impairment proxy -> ReceiverEndpoint
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "common", "pcstream_core"))

from pcstream_core.harness import Link  # noqa: E402
from pcstream_core.ratecontrol import DelayController  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--loss", type=float, default=0.0, help="loss probability, e.g. 0.02")
    ap.add_argument("--burst", type=int, default=1, help="packets lost per loss event")
    ap.add_argument("--delay", type=float, default=0.0, help="one-way delay in ms")
    ap.add_argument("--jitter", type=float, default=0.0, help="extra random delay in ms")
    ap.add_argument("--rate", type=float, default=0.0, help="bottleneck in Mbit/s, 0 = none")
    ap.add_argument("--queue", type=float, default=300.0, help="bottleneck queue in ms")
    ap.add_argument("--fec", type=int, default=0, help="fixed FEC overhead in percent")
    ap.add_argument("--no-fec-auto", action="store_true")
    ap.add_argument("--level", type=int, default=-1, help="pin a ladder level")
    ap.add_argument("--start-level", type=int, default=3)
    ap.add_argument("--no-hole-fill", action="store_true")
    a = ap.parse_args()

    link = Link(
        proxy_kwargs=dict(loss=a.loss, burst_len=a.burst, delay_s=a.delay / 1e3,
                          jitter_s=a.jitter / 1e3, rate_bps=a.rate * 1e6,
                          queue_s=a.queue / 1e3),
        sender_kwargs=dict(fixed_level=a.level, start_level=a.start_level,
                           fec_percent=a.fec, fec_auto=not a.no_fec_auto,
                           controller=DelayController()),
        receiver_kwargs=dict(hole_fill=not a.no_hole_fill))
    link.start()
    print("  t   level  target  sending  queue   loss  fec")
    print("  s          Mbit/s  Mbit/s     ms      %    %")

    def tick(lk, t):
        if int(round(t * 10)) % 10 == 0:
            s = lk.sender.stats()
            print("%4.0f  %5d  %6.2f  %7.2f  %5.0f  %5.1f  %3d" % (
                t, s["level_index"], s["target_bps"] / 1e6, s["measured_bps"] / 1e6,
                s["qdelay_ms"], 100 * s["loss"], s["fec_percent"]))

    try:
        link.run(a.seconds, on_tick=tick)
    finally:
        s = link.summary()
        link.stop()
    print()
    print("frames sent / received / complete : %d / %d / %d" % (
        s["frames_sent"], s["frames_received"], s["frames_complete"]))
    print("chunks delivered                  : %.2f %%  (%d rebuilt by FEC)" % (
        100 * s["chunk_delivery"], s["chunks_recovered"]))
    print("received data bit-exact           : %s" % s["all_exact"])
    print("proxy drops (random / queue)      : %d / %d" % (
        s["proxy_dropped_loss"], s["proxy_dropped_queue"]))
    print("late / malformed packets          : %d / %d" % (
        s["receiver"]["late_packets"], s["receiver"]["bad_packets"]))
    print("points in last cloud              : %d" % link.points_last)
    rtt = s["sender"]["rtt_ms"]
    print("round-trip time                   : %s" % ("n/a" if rtt is None else "%.1f ms" % rtt))


if __name__ == "__main__":
    main()
