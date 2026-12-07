"""Delay-based rate control and quality-ladder selection (sender side).

DelayController turns receiver feedback into a target bitrate. It is a small
AIMD controller in the spirit of SCReAM/GCC, kept simple on purpose: the
interface (on_feedback -> target_bps) is the place to plug in a full SCReAM
implementation later.

LevelSelector maps the target bitrate onto the ladder of quality levels.
"""
from __future__ import annotations

from collections import deque

from .packetizer import level_cost


class DelayController(object):
    def __init__(self, min_bps=300e3, max_bps=8e6, start_bps=2e6,
                 qdelay_low_s=0.020, qdelay_high_s=0.060, loss_high=0.05,
                 base_window_s=30.0, feedback_timeout_s=0.5, cut_holdoff_s=0.2):
        self.min_bps = float(min_bps)
        self.max_bps = float(max_bps)
        self.target_bps = float(min(max(start_bps, min_bps), max_bps))
        self.qdelay_low_s = qdelay_low_s
        self.qdelay_high_s = qdelay_high_s
        self.loss_high = loss_high
        self.base_window_s = base_window_s
        self.feedback_timeout_s = feedback_timeout_s
        self.cut_holdoff_s = cut_holdoff_s
        self._base = deque()  # (time, owd_min_us), monotonically increasing values
        self._last_fb = None
        self._last_timeout_cut = None
        self._last_cut = None
        self._prev_qdelay = 0.0
        self.qdelay_s = 0.0
        self.loss = 0.0
        self.loss_ewma = 0.0

    def _clamp(self):
        self.target_bps = min(self.max_bps, max(self.min_bps, self.target_bps))

    def _baseline(self, now, owd_min_us):
        while self._base and self._base[-1][1] >= owd_min_us:
            self._base.pop()
        self._base.append((now, owd_min_us))
        while self._base[0][0] < now - self.base_window_s:
            self._base.popleft()
        return self._base[0][1]

    def on_feedback(self, now, fb, sending_bps=None):
        """fb: wire.Feedback. sending_bps: what we currently put on the wire."""
        self._last_fb = now
        self._last_timeout_cut = None
        if fb.interval_expected > 0:
            lost = max(0, fb.interval_expected - fb.interval_received)
            self.loss = lost / float(fb.interval_expected)
        else:
            self.loss = 0.0
        self.loss_ewma += 0.2 * (self.loss - self.loss_ewma)
        if fb.interval_received > 0:
            base = self._baseline(now, fb.owd_min_us)
            self.qdelay_s = max(0.0, (fb.owd_mean_us - base) * 1e-6)

        # A cut needs time to show up in the measurements, and a queue that is
        # already draining needs no further cut. Without these two guards the
        # controller keeps cutting while the old backlog empties.
        settled = self._last_cut is None or now - self._last_cut >= self.cut_holdoff_s
        draining = (self.qdelay_s < 0.9 * self._prev_qdelay
                    or self.qdelay_s < self._prev_qdelay - 0.010)
        # Cuts start from what is actually being sent: while application-limited
        # the target may sit well above the real rate, and cutting only the
        # target would change nothing on the wire.
        cut_from = min(self.target_bps, sending_bps) if sending_bps else self.target_bps
        # Loss is judged on its running average: a single bad 100 ms interval on
        # a radio link is not evidence of congestion.
        if self.loss_ewma > self.loss_high:
            if settled:
                self.target_bps = 0.7 * cut_from
                self._last_cut = now
        elif self.qdelay_s > self.qdelay_high_s:
            if settled and not draining:
                self.target_bps = 0.85 * cut_from
                self._last_cut = now
        elif self.qdelay_s < self.qdelay_low_s:
            self.target_bps = self.target_bps * 1.03 + 50e3
        # between low and high: hold
        self._prev_qdelay = self.qdelay_s

        if sending_bps:
            # application-limited: do not let the target run far ahead of use
            # (4x leaves room to climb one ladder step, which can double the rate)
            self.target_bps = min(self.target_bps, max(4.0 * sending_bps, self.min_bps))
        self._clamp()
        return self.target_bps

    def on_tick(self, now):
        """Call a few times per second; backs off when feedback stops arriving."""
        if self._last_fb is None:
            return self.target_bps
        silent = now - self._last_fb
        if silent > self.feedback_timeout_s:
            last = self._last_timeout_cut or self._last_fb
            if now - last >= self.feedback_timeout_s:
                self.target_bps *= 0.5
                self._last_timeout_cut = now
                self._clamp()
        return self.target_bps


class LevelSelector(object):
    """Pick the best ladder level whose estimated bitrate fits the target.

    Steps down at once, as far as needed. Steps up one level at a time, and
    only after `hold_s` without a switch. When a step up has to be undone
    within `probe_fail_s`, the link evidently cannot carry that level: it is
    blocked for a back-off time that doubles on every repeated failure (up to
    `max_backoff_s`). Climbing back to levels below the blocked one stays fast.
    """

    def __init__(self, ladder, hold_s=1.0, up_margin=0.85, start_index=0,
                 probe_fail_s=3.0, max_backoff_s=30.0):
        self.ladder = tuple(ladder)
        self.index = min(max(0, start_index), len(self.ladder) - 1)
        self.hold_s = hold_s
        self.up_margin = up_margin
        self.probe_fail_s = probe_fail_s
        self.max_backoff_s = max_backoff_s
        self.backoff_s = 0.0
        self.blocked_index = -1      # this level and better ones are blocked ...
        self.blocked_until = 0.0     # ... until this time
        self._last_switch = None
        self._last_up = None         # (time, index reached)

    @property
    def level(self):
        return self.ladder[self.index]

    def estimate(self, index, measured_bps):
        """Bitrate level `index` would need, scaled from the current measurement."""
        cur = level_cost(self.ladder[self.index])
        return measured_bps * level_cost(self.ladder[index]) / cur

    def update(self, now, target_bps, measured_bps):
        if not measured_bps or measured_bps <= 0:
            return self.level
        if measured_bps > target_bps:
            new = self.index
            while new < len(self.ladder) - 1 and self.estimate(new, measured_bps) > target_bps:
                new += 1
            if new != self.index:
                if self._last_up is not None and now - self._last_up[0] < self.probe_fail_s:
                    self.backoff_s = min(self.max_backoff_s, max(2.0 * self.backoff_s, 4.0))
                    self.blocked_index = self._last_up[1]
                    self.blocked_until = now + self.backoff_s
                self._last_up = None
                self.index = new
                self._last_switch = now
        elif self.index > 0 and (self._last_switch is None
                                 or now - self._last_switch >= self.hold_s):
            cand = self.index - 1
            if cand <= self.blocked_index and now < self.blocked_until:
                return self.level
            if self.estimate(cand, measured_bps) <= self.up_margin * target_bps:
                if self._last_up is not None and now - self._last_up[0] >= self.probe_fail_s \
                        and cand < self.blocked_index:
                    self.backoff_s = 0.0     # the blocked level held: forgive
                    self.blocked_index = -1
                self.index = cand
                self._last_switch = now
                self._last_up = (now, cand)
        return self.level
