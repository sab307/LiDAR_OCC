#!/usr/bin/env bash
# Impair a real interface with tc/netem (needs root). Use it on the SENDER
# machine for the egress direction of the link under test.
#
#   sudo tools/netem.sh wg0 lte        # typical LTE:   40 ms +-10, 0.5 % loss, 10 Mbit/s
#   sudo tools/netem.sh wg0 poor       # cell edge:     80 ms +-30, 2 % loss,   2 Mbit/s
#   sudo tools/netem.sh wg0 bursty     # bursty loss:   40 ms +-10, 3 % loss in bursts
#   sudo tools/netem.sh wg0 custom "delay 60ms 20ms loss 1% rate 3mbit"
#   sudo tools/netem.sh wg0 clear
#   sudo tools/netem.sh wg0 show
#
# The profiles are starting points for experiments, not measurements of any
# particular network.
set -euo pipefail

IFACE="${1:?interface, e.g. wg0}"
MODE="${2:?lte | poor | bursty | custom | clear | show}"

case "$MODE" in
  clear)  tc qdisc del dev "$IFACE" root 2>/dev/null || true ;;
  show)   tc -s qdisc show dev "$IFACE" ;;
  lte)    tc qdisc replace dev "$IFACE" root netem delay 40ms 10ms distribution normal loss 0.5% rate 10mbit limit 200 ;;
  poor)   tc qdisc replace dev "$IFACE" root netem delay 80ms 30ms distribution normal loss 2% rate 2mbit limit 100 ;;
  bursty) tc qdisc replace dev "$IFACE" root netem delay 40ms 10ms loss gemodel 1% 25% 100% 0% rate 10mbit limit 200 ;;
  custom) # shellcheck disable=SC2086
          tc qdisc replace dev "$IFACE" root netem ${3:?netem arguments} ;;
  *)      echo "unknown mode: $MODE" >&2; exit 2 ;;
esac
[ "$MODE" = show ] || tc qdisc show dev "$IFACE"
