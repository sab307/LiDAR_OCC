from pcstream_core import wire
from pcstream_core.packetizer import DEFAULT_LADDER, level_cost
from pcstream_core.ratecontrol import DelayController, LevelSelector


def _fb(owd_us, expected=60, received=60):
    return wire.Feedback(0, 0, expected, received, owd_us, owd_us, 0, 0, 1, 1)


def test_rate_grows_while_the_queue_is_empty():
    c = DelayController(start_bps=1e6, max_bps=4e6)
    for k in range(100):
        c.on_feedback(k * 0.1, _fb(1000))
    assert c.target_bps == 4e6


def test_rising_delay_cuts_the_rate_before_any_loss():
    c = DelayController(start_bps=4e6)
    c.on_feedback(0.0, _fb(1000))
    before = c.target_bps
    for k in range(1, 11):
        c.on_feedback(k * 0.11, _fb(1000 + 100000))  # +100 ms queue, zero loss
    assert c.target_bps < 0.5 * before
    assert c.qdelay_s > 0.09


def test_constant_clock_offset_is_ignored():
    c = DelayController(start_bps=1e6, max_bps=2e6)
    for k in range(60):
        c.on_feedback(k * 0.1, _fb(-123456789))
    assert c.qdelay_s == 0.0 and c.target_bps == 2e6


def test_sustained_loss_cuts_harder_and_floor_holds():
    c = DelayController(start_bps=2e6, min_bps=300e3)
    c.on_feedback(0.0, _fb(0, expected=100, received=80))
    assert c.target_bps > 2e6                     # one bad interval is not congestion
    for k in range(1, 4):
        c.on_feedback(k * 0.3, _fb(0, expected=100, received=80))
    assert c.target_bps < 0.75 * 2.1e6            # sustained loss is
    for k in range(4, 60):
        c.on_feedback(k * 0.3, _fb(0, expected=100, received=50))
    assert c.target_bps == 300e3


def test_light_random_loss_does_not_cut():
    c = DelayController(start_bps=2e6, max_bps=4e6)
    for k in range(100):
        c.on_feedback(k * 0.1, _fb(0, expected=64, received=64 if k % 3 else 60))
    assert c.target_bps == 4e6


def test_application_limited_target_does_not_run_away():
    c = DelayController(start_bps=1e6, max_bps=50e6)
    for k in range(200):
        c.on_feedback(k * 0.1, _fb(0), sending_bps=1e6)
    assert c.target_bps <= 4e6


def test_feedback_silence_backs_off():
    c = DelayController(start_bps=4e6, feedback_timeout_s=0.5)
    c.on_feedback(0.0, _fb(0))
    start = c.target_bps
    c.on_tick(0.3)
    assert c.target_bps == start
    c.on_tick(0.6)
    c.on_tick(0.7)
    assert c.target_bps == start / 2
    c.on_tick(1.2)
    assert c.target_bps == start / 4


def test_selector_steps_down_immediately_and_up_slowly():
    s = LevelSelector(DEFAULT_LADDER, hold_s=1.0)
    full = 4.4e6
    s.update(0.0, 1.5e6, full)
    assert s.index >= 3
    assert full * level_cost(s.level) <= 1.5e6
    idx = s.index
    measured = full * level_cost(s.level)
    s.update(0.5, 8e6, measured)        # inside the hold time: no change
    assert s.index == idx
    s.update(1.5, 8e6, measured)        # one step up, not a jump to the top
    assert s.index == idx - 1


def test_selector_stays_put_when_the_next_level_would_not_fit():
    s = LevelSelector(DEFAULT_LADDER, start_index=3)
    measured = 1.4e6
    need = s.estimate(2, measured)
    s.update(10.0, need * 1.05, measured)   # fits, but not with the safety margin
    assert s.index == 3


def test_failed_probe_blocks_that_level_but_not_the_climb_back():
    s = LevelSelector(DEFAULT_LADDER, hold_s=1.0, start_index=3)
    full = 4.4e6

    def m():
        return full * level_cost(s.level)

    s.update(10.0, 8e6, m())                 # probe: step up to level 2
    assert s.index == 2
    s.update(10.5, 0.6e6, m())               # undone at once, and overshoots down
    assert s.index == 5 and s.blocked_index == 2 and s.backoff_s == 4.0
    s.update(11.6, 8e6, m())                 # climbing back is not slowed ...
    s.update(12.7, 8e6, m())
    assert s.index == 3
    s.update(13.8, 8e6, m())                 # ... but level 2 is blocked for 4 s
    assert s.index == 3
    s.update(14.6, 8e6, m())                 # back-off over: probe again
    assert s.index == 2
    s.update(15.0, 0.6e6, m())               # fails again: back-off doubles
    assert s.backoff_s == 8.0


def test_a_probe_that_holds_clears_the_block():
    s = LevelSelector(DEFAULT_LADDER, hold_s=1.0, start_index=3)
    full = 4.4e6
    s.update(10.0, 8e6, full * level_cost(s.level))
    s.update(10.5, 1.5e6, full * level_cost(s.level))
    assert s.index == 3 and s.blocked_index == 2
    s.update(15.0, 8e6, full * level_cost(s.level))
    assert s.index == 2
    s.update(20.0, 8e6, full * level_cost(s.level))   # level 2 held for 5 s
    assert s.index == 1 and s.blocked_index == -1 and s.backoff_s == 0.0
