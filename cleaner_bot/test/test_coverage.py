"""Unit tests for the coverage planner (no ROS needed):  python3 -m pytest test/test_coverage.py"""
import math

import numpy as np
import pytest

from cleaner_bot.coverage import Segment, allowed_mask, find_bypass, plan_coverage, project_on

RES = 0.05


def room(w_m, h_m, wall=0.1):
    """Empty rectangular room with walls, as an OccupancyGrid-style array."""
    w, h = int(round(w_m / RES)), int(round(h_m / RES))
    g = np.zeros((h, w), dtype=np.int8)
    t = int(round(wall / RES))
    g[:t, :] = g[-t:, :] = g[:, :t] = g[:, -t:] = 100
    return g


def cells_on_segment(seg, origin=(0.0, 0.0)):
    n = max(2, int(seg.length / (RES / 2)))
    for i in range(n + 1):
        x = seg.x0 + (seg.x1 - seg.x0) * i / n
        y = seg.y0 + (seg.y1 - seg.y0) * i / n
        yield int((y - origin[1]) / RES), int((x - origin[0]) / RES)


def test_empty_room_lanes_are_straight_and_parallel():
    g = room(6.0, 4.0)
    segs = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5, direction='x')
    # usable band in y: 0.1 + 0.4 .. 4.0 - 0.1 - 0.4 = 3.0 m -> 0, 0.5 .. 3.0 + an edge lane
    assert 6 <= len(segs) <= 8
    assert all(abs(s.y0 - s.y1) < 1e-9 for s in segs)
    ys = sorted(s.y0 for s in segs)
    gaps = np.diff(ys)
    assert gaps.max() <= 0.5 + 1e-9
    # boustrophedon: consecutive lanes are driven in opposite directions
    for a, b in zip(segs, segs[1:]):
        assert math.copysign(1, a.x1 - a.x0) != math.copysign(1, b.x1 - b.x0)


def test_segments_never_cross_blocked_cells():
    g = room(8.0, 6.0)
    g[40:80, 60:100] = 100          # a 2 x 2 m obstacle in the middle
    clearance = 0.4
    mask = allowed_mask(g, RES, clearance)
    segs = plan_coverage(g, RES, (0.0, 0.0), clearance=clearance, spacing=0.5)
    assert segs
    for s in segs:
        for r, c in cells_on_segment(s):
            assert mask[r, c], f'segment {s} crosses a blocked cell ({r}, {c})'


def test_obstacle_splits_floor_into_several_cells():
    g = room(8.0, 6.0)
    g[40:80, 60:100] = 100
    segs = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5, direction='x')
    # below, left, right, above the obstacle
    assert len({s.cell for s in segs}) == 4
    # each cell is driven as one contiguous block (no coming back later)
    order = [s.cell for s in segs]
    blocks = [c for i, c in enumerate(order) if i == 0 or order[i - 1] != c]
    assert len(blocks) == len(set(blocks))


def test_auto_direction_picks_fewer_lanes():
    g = room(2.0, 10.0)             # long corridor along y
    segs = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5, direction='auto')
    assert all(abs(s.x0 - s.x1) < 1e-9 for s in segs), 'lanes should run along the corridor'


def test_unknown_space_is_not_planned():
    g = room(6.0, 4.0)
    g[:, 60:] = -1                   # right half never mapped
    segs = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5)
    assert max(max(s.x0, s.x1) for s in segs) < 3.0 - 0.4


def test_start_position_picks_nearest_corner():
    g = room(6.0, 4.0)
    segs = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5,
                         direction='x', start=(5.5, 3.5))
    first = segs[0]
    assert first.x0 > 4.5 and first.y0 > 2.5


def test_end_margin_shortens_lanes():
    g = room(6.0, 4.0)
    full = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5, direction='x')
    short = plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5, direction='x',
                          end_margin=0.2)
    assert len(full) == len(short)
    for a, b in zip(sorted(full, key=lambda s: s.y0), sorted(short, key=lambda s: s.y0)):
        assert a.length - b.length == pytest.approx(0.4, abs=1e-6)


def test_no_free_space_returns_empty():
    g = np.full((20, 20), 100, dtype=np.int8)
    assert plan_coverage(g, RES, (0.0, 0.0), clearance=0.4, spacing=0.5) == []


def test_bad_direction_raises():
    with pytest.raises(ValueError):
        plan_coverage(room(3, 3), RES, (0, 0), 0.4, 0.5, direction='z')


def _lane_with_box(box_x0, box_x1):
    """10 x 4 m costmap, a lane along y = 2 from x = 1 to 9, a box across it."""
    g = np.zeros((80, 200), dtype=np.int8)
    g[36:44, int(box_x0 / RES):int(box_x1 / RES)] = 100       # y 1.8..2.2
    return g, Segment(1.0, 2.0, 9.0, 2.0)


def test_bypass_resumes_after_the_obstacle():
    g, seg = _lane_with_box(4.0, 5.0)
    start, resume = find_bypass(g, RES, (0.0, 0.0), seg, s_from=2.0, clearance=0.5, margin=0.3)
    assert start == pytest.approx(2.5, abs=0.1)      # x = 3.5: 0.5 m before the box
    assert resume == pytest.approx(4.8, abs=0.1)     # x = 5.5 + margin


def test_bypass_blind_skip_when_the_costmap_shows_nothing():
    g, seg = _lane_with_box(0.0, 0.0)
    start, resume = find_bypass(g, RES, (0.0, 0.0), seg, s_from=3.0, clearance=0.5,
                                blind_skip=1.5, margin=0.3)
    assert start == pytest.approx(3.0)
    assert resume == pytest.approx(4.8)


def test_bypass_drops_the_rest_when_blocked_near_the_end():
    g, seg = _lane_with_box(8.0, 8.6)
    start, resume = find_bypass(g, RES, (0.0, 0.0), seg, s_from=5.8, clearance=0.5)
    assert start == pytest.approx(6.5, abs=0.1)
    assert resume is None


def test_project_on_clamps():
    seg = Segment(1.0, 2.0, 9.0, 2.0)
    assert project_on(seg, 4.0, 2.7) == pytest.approx(3.0)
    assert project_on(seg, -5.0, 2.0) == 0.0
    assert project_on(seg, 20.0, 2.0) == pytest.approx(8.0)
