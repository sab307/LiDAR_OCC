import random

from pcstream_core import fec, wire


def _bodies(n, seed=0):
    rnd = random.Random(seed)
    return [wire.pack_body(i * 16, 16, wire.CODEC_RAW,
                           bytes(rnd.getrandbits(8) for _ in range(rnd.randint(1, 900))))
            for i in range(n)]


def test_group_count():
    assert fec.groups_for(64, 0) == 0
    assert fec.groups_for(1, 20) == 0
    assert fec.groups_for(64, 10) == 7
    assert fec.groups_for(64, 15) == 10
    assert fec.groups_for(10000, 20) == 255


def test_recovers_any_single_loss():
    bodies = _bodies(23)
    reps = dict(enumerate(fec.make_repairs(bodies, 4)))
    for lost in range(len(bodies)):
        have = {i: b for i, b in enumerate(bodies) if i != lost}
        assert fec.recover(have, len(bodies), reps, 4) == {lost: bodies[lost]}


def test_recovers_burst_up_to_group_count():
    bodies = _bodies(40, seed=2)
    reps = dict(enumerate(fec.make_repairs(bodies, 6)))
    lost = set(range(11, 17))  # 6 consecutive chunks, one per group
    have = {i: b for i, b in enumerate(bodies) if i not in lost}
    got = fec.recover(have, len(bodies), reps, 6)
    assert got == {i: bodies[i] for i in lost}


def test_two_losses_in_one_group_are_not_invented():
    bodies = _bodies(12, seed=3)
    reps = dict(enumerate(fec.make_repairs(bodies, 3)))
    have = {i: b for i, b in enumerate(bodies) if i not in (0, 3)}
    assert fec.recover(have, len(bodies), reps, 3) == {}


def test_missing_repair_packet():
    bodies = _bodies(8, seed=4)
    reps = dict(enumerate(fec.make_repairs(bodies, 2)))
    del reps[1]
    have = {i: b for i, b in enumerate(bodies) if i != 1}
    assert fec.recover(have, len(bodies), reps, 2) == {}
