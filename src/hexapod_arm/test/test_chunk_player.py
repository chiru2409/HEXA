import numpy as np
from hexapod_arm.chunk_player import ChunkPlayer


def ramp(start, n, step=0.01, dim=6):
    return [np.full(dim, start + i * step, np.float32) for i in range(n)]


def test_plays_in_order_and_requests_early():
    p = ChunkPlayer(prefetch=4, blend=0)
    assert p.need_request() and p.next_action() is None
    p.on_chunk(ramp(0.0, 10))
    assert not p.need_request()
    vals = [p.next_action()[0] for _ in range(10)]
    assert np.allclose(vals, [i * 0.01 for i in range(10)])
    assert p.next_action() is None


def test_prefetch_threshold():
    p = ChunkPlayer(prefetch=4, blend=0)
    p.on_chunk(ramp(0.0, 10))
    for _ in range(5):
        p.next_action()
    assert not p.need_request()      # 5 left
    p.next_action()
    assert p.need_request()          # 4 left


def test_skip_drops_stale_actions():
    p = ChunkPlayer(blend=0)
    p.on_chunk(ramp(0.0, 10), skip=3)
    assert np.isclose(p.next_action()[0], 0.03)


def test_blend_removes_jump():
    p = ChunkPlayer(prefetch=4, blend=3)
    p.on_chunk(ramp(0.0, 3))
    for _ in range(3):
        last = p.next_action()
    p.on_chunk(ramp(1.0, 10))        # new chunk starts 1.0 away
    first = p.next_action()
    assert abs(first[0] - last[0]) < 0.3          # was ~1.0 without blending
    seq = [first[0]] + [p.next_action()[0] for _ in range(5)]
    assert all(b > a for a, b in zip(seq, seq[1:]))   # smooth, monotonic approach
    assert np.isclose(seq[4], 1.04, atol=1e-5)        # blending over after 3 steps


def test_clear():
    p = ChunkPlayer()
    p.on_chunk(ramp(0.0, 5))
    p.next_action()
    p.clear()
    assert p.next_action() is None and p.last is None
