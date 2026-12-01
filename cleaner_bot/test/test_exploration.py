import numpy as np

from cleaner_bot.exploration import find_frontiers, frontier_mask, frontier_near, save_map

RES = 0.05


def half_known_room():
    """10 x 6 m room with walls; only the left 4 m has been seen."""
    g = np.full((120, 200), -1, dtype=np.int8)
    g[:, :80] = 0
    g[0:2, :80] = 100
    g[-2:, :80] = 100
    g[:, 0:2] = 100
    return g


def test_frontier_is_the_edge_of_the_known_floor():
    fm = frontier_mask(half_known_room())
    cols = np.unique(np.nonzero(fm)[1])
    assert list(cols) == [79]


def test_goal_is_reachable_and_clear_of_walls():
    f = find_frontiers(half_known_room(), RES, (0.0, 0.0), robot=(1.0, 3.0), clearance=0.6)
    assert len(f) == 1
    assert abs(f[0].x - 3.975) < 0.05 and abs(f[0].y - 3.0) < 0.1
    assert 3.0 < f[0].gx <= 4.0 and 0.6 < f[0].gy < 5.4


def test_fully_known_room_has_no_frontier():
    g = half_known_room()
    g[:, 80:] = 0
    g[:, -2:] = 100
    g[0:2, :] = 100
    g[-2:, :] = 100
    assert find_frontiers(g, RES, (0.0, 0.0), robot=(1.0, 3.0)) == []


def test_frontier_behind_a_wall_is_unreachable():
    g = half_known_room()
    g[:, 40:42] = 100                       # wall cuts the known part in two
    assert find_frontiers(g, RES, (0.0, 0.0), robot=(1.0, 3.0)) == []


def test_small_clusters_and_blacklist_are_ignored():
    g = np.zeros((120, 200), dtype=np.int8)
    g[0:2, :] = g[-2:, :] = g[:, 0:2] = g[:, -2:] = 100
    g[60, 100] = -1                         # one unknown cell: noise
    assert find_frontiers(g, RES, (0.0, 0.0), robot=(1.0, 3.0)) == []
    g = half_known_room()
    assert find_frontiers(g, RES, (0.0, 0.0), (1.0, 3.0), blacklist=[(4.0, 3.0)]) == []


def test_nearer_frontier_first():
    g = half_known_room()
    g[:, 150:] = 0                          # second known area far right, walls around
    g[0:2, 150:] = g[-2:, 150:] = 100
    g[:, -2:] = 100
    g[:, 81:149] = -1
    f = find_frontiers(g, RES, (0.0, 0.0), robot=(1.0, 3.0))
    assert len(f) == 1                      # the right area is not connected to the robot
    assert f[0].x < 5.0


def test_frontier_near():
    g = half_known_room()
    assert frontier_near(g, RES, (0.0, 0.0), 4.0, 3.0, 0.5)
    assert not frontier_near(g, RES, (0.0, 0.0), 1.0, 3.0, 0.5)


def test_save_map_roundtrip(tmp_path):
    g = half_known_room()
    yaml = save_map(str(tmp_path / 'sub' / 'm'), g, RES, (-1.0, -2.0))
    text = open(yaml).read()
    assert 'image: m.pgm' in text and 'origin: [-1.0, -2.0, 0.0]' in text
    data = open(tmp_path / 'sub' / 'm.pgm', 'rb').read()
    header = b'P5\n200 120\n255\n'
    assert data.startswith(header)
    img = np.frombuffer(data[len(header):], dtype=np.uint8).reshape(120, 200)[::-1]
    assert img[60, 10] == 254 and img[0, 10] == 0 and img[60, 150] == 205


def test_curved_frontier_point_lies_on_the_frontier():
    g = np.full((120, 200), -1, dtype=np.int8)
    g[:80, :80] = 0                         # known L-corner: frontier along two edges
    g[0:2, :80] = 100
    g[:80, 0:2] = 100
    f = find_frontiers(g, RES, (0.0, 0.0), robot=(1.0, 1.0))
    assert len(f) == 1
    assert frontier_near(g, RES, (0.0, 0.0), f[0].x, f[0].y, 0.06)
