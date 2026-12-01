"""Floor plane fit of the depth camera cloud (no ROS needed)."""
import math

import numpy as np
import pytest

from cleaner_bot.floor_filter import fit_floor

rng = np.random.default_rng(0)


def floor(pitch_deg, n=4000, x=(0.7, 4.0), y=(-1.5, 1.5)):
    p = np.c_[rng.uniform(*x, n), rng.uniform(*y, n), np.zeros(n)]
    p[:, 2] = math.tan(math.radians(pitch_deg)) * p[:, 0] + rng.normal(0, 0.005, n)
    return p


def box(x0, x1, y0, y1, h, n=1500):
    """Top and front face of a box standing on the (level) floor."""
    top = np.c_[rng.uniform(x0, x1, n), rng.uniform(y0, y1, n), np.full(n, h)]
    front = np.c_[np.full(n, x0), rng.uniform(y0, y1, n), rng.uniform(0, h, n)]
    return np.r_[top, front]


@pytest.mark.parametrize('pitch', [0.0, 2.0, -3.0, 5.0])
def test_tilted_floor_is_levelled(pitch):
    p = floor(pitch)
    a, b, c = fit_floor(p)
    resid = p[:, 2] - (a * p[:, 0] + b * p[:, 1] + c)
    assert np.abs(resid).max() < 0.03          # far floor no longer looks like an obstacle


def tilt(p, pitch_deg):
    """What the camera sees when the robot pitches: the whole scene rotates about the y axis."""
    t = math.radians(pitch_deg)
    rot = np.array([[math.cos(t), 0, -math.sin(t)], [0, 1, 0], [math.sin(t), 0, math.cos(t)]])
    return p @ rot.T


def test_low_pallet_stays_an_obstacle():
    pallet = box(1.8, 3.0, -0.5, 0.5, 0.15)
    p = tilt(np.r_[floor(0.0), pallet], 4.0)
    a, b, c = fit_floor(p)
    top = tilt(pallet, 4.0)[:1500]
    heights = (top[:, 2] - (a * top[:, 0] + b * top[:, 1] + c)) * math.cos(math.atan(a))
    assert heights == pytest.approx(0.15, abs=0.02)


def test_pallet_filling_the_view_is_not_taken_for_the_floor():
    near_floor = floor(0.0, n=300, x=(0.7, 0.9))
    p = np.r_[near_floor, box(0.9, 4.0, -1.5, 1.5, 0.15, n=6000)]
    plane = fit_floor(p)
    assert plane is None or abs(plane[2]) < 0.02


def test_no_floor_in_view():
    wall = np.c_[np.full(2000, 0.8), rng.uniform(-1, 1, 2000), rng.uniform(0.2, 0.6, 2000)]
    assert fit_floor(wall) is None
