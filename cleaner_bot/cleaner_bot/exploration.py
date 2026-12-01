"""Frontier exploration on an occupancy grid. Pure numpy/scipy, no ROS.

A frontier cell is a free cell next to an unknown one: the edge of what the lidar has seen.
Each cycle the robot drives to the best frontier, the lidar looks past it and SLAM grows the map;
when no reachable frontier is left the whole floor is known.

  1. frontier cells -> 8-connected clusters; tiny clusters (noise, rays through gaps) are dropped
  2. goal of a cluster = the reachable cell nearest to its centroid that is more than `clearance`
     from obstacles (unknown space does not count as an obstacle, or no goal could ever be
     next to a frontier). "Reachable" = in the same connected free region as the robot.
  3. clusters are ranked by distance - size_weight * size: near and big first

Grid convention as in coverage.py: grid[row, col], row 0 at origin y, -1 unknown, 0..100.
"""
from dataclasses import dataclass
import math
import os

import numpy as np
from scipy import ndimage

FOUR = ndimage.generate_binary_structure(2, 1)
EIGHT = ndimage.generate_binary_structure(2, 2)


@dataclass
class Frontier:
    x: float            # middle frontier cell (map frame)
    y: float
    gx: float           # goal: reachable cell near the centroid
    gy: float
    size: float         # length of the frontier [m] (cells * resolution)
    dist: float         # straight-line distance robot -> goal [m]
    cost: float


def frontier_mask(grid, occupied_threshold=50):
    grid = np.asarray(grid)
    free = (grid >= 0) & (grid < occupied_threshold)
    near_unknown = ndimage.binary_dilation(grid < 0, structure=FOUR)
    return free & near_unknown


def find_frontiers(grid, resolution, origin, robot, clearance=0.6, min_size=0.5,
                   goal_radius=2.0, size_weight=0.5, blacklist=(), blacklist_radius=0.8,
                   occupied_threshold=50):
    """Reachable frontiers, best first. robot = (x, y) in the map frame."""
    grid = np.asarray(grid)
    h, w = grid.shape
    ox, oy = origin
    free = (grid >= 0) & (grid < occupied_threshold)
    occupied = grid >= occupied_threshold
    dist = ndimage.distance_transform_edt(~occupied) * resolution
    safe = free & (dist > clearance)

    # region the robot can drive in. The dock may be closer to a wall than `clearance`:
    # then take every safe region within 1 m of the robot.
    regions, _ = ndimage.label(safe, structure=EIGHT)
    rc = int((robot[0] - ox) / resolution), int((robot[1] - oy) / resolution)
    r = int(math.ceil(1.0 / resolution))
    window = regions[max(rc[1] - r, 0):rc[1] + r + 1, max(rc[0] - r, 0):rc[0] + r + 1]
    ids = np.unique(window[window > 0])
    if ids.size == 0:
        return []
    rows, cols = np.nonzero(np.isin(regions, ids))
    reach_x = ox + (cols + 0.5) * resolution
    reach_y = oy + (rows + 0.5) * resolution

    labels, n = ndimage.label(frontier_mask(grid, occupied_threshold), structure=EIGHT)
    if n == 0:
        return []
    fr, fc = np.nonzero(labels)
    fl = labels[fr, fc]
    order = np.argsort(fl, kind='stable')
    fr, fc, fl = fr[order], fc[order], fl[order]
    splits = np.flatnonzero(np.diff(fl)) + 1
    bl = np.asarray(blacklist, dtype=float).reshape(-1, 2)
    out = []
    for rows_k, cols_k in zip(np.split(fr, splits), np.split(fc, splits)):
        size = rows_k.size * resolution
        if size < min_size:
            continue
        # the frontier cell nearest to the centroid (the centroid of a curved frontier may lie
        # off the frontier, in known or unknown space)
        i = int(np.argmin((rows_k - rows_k.mean()) ** 2 + (cols_k - cols_k.mean()) ** 2))
        fx = ox + (cols_k[i] + 0.5) * resolution
        fy = oy + (rows_k[i] + 0.5) * resolution
        if bl.size and np.min(np.hypot(bl[:, 0] - fx, bl[:, 1] - fy)) < blacklist_radius:
            continue
        d2 = (reach_x - fx) ** 2 + (reach_y - fy) ** 2
        i = int(np.argmin(d2))
        if d2[i] > goal_radius ** 2:
            continue            # nowhere to stand near it (beyond a gap the robot cannot pass)
        gx, gy = float(reach_x[i]), float(reach_y[i])
        d = math.hypot(gx - robot[0], gy - robot[1])
        out.append(Frontier(fx, fy, gx, gy, size, d, d - size_weight * min(size, 5.0)))
    out.sort(key=lambda f: f.cost)
    return out


def frontier_near(grid, resolution, origin, x, y, radius, occupied_threshold=50):
    """Is any frontier cell left within `radius` of (x, y)?"""
    fm = frontier_mask(grid, occupied_threshold)
    ox, oy = origin
    r = int(math.ceil(radius / resolution))
    c, rw = int((x - ox) / resolution), int((y - oy) / resolution)
    sub = fm[max(rw - r, 0):rw + r + 1, max(c - r, 0):c + r + 1]
    if not sub.any():
        return False
    rows, cols = np.nonzero(sub)
    px = ox + (cols + max(c - r, 0) + 0.5) * resolution
    py = oy + (rows + max(rw - r, 0) + 0.5) * resolution
    return bool(np.any(np.hypot(px - x, py - y) <= radius))


def save_map(path, grid, resolution, origin, free_thresh=0.25, occupied_thresh=0.65):
    """Write `path`.pgm + `path`.yaml (map_server trinary format). Returns the yaml path."""
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    grid = np.asarray(grid)
    img = np.full(grid.shape, 205, dtype=np.uint8)              # unknown
    img[(grid >= 0) & (grid < free_thresh * 100)] = 254         # free
    img[grid >= occupied_thresh * 100] = 0                      # occupied
    img = img[::-1]                                             # image row 0 = top (max y)
    with open(path + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())
    with open(path + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(path)}.pgm\nmode: trinary\n'
                f'resolution: {resolution}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n'
                f'negate: 0\noccupied_thresh: {occupied_thresh}\nfree_thresh: {free_thresh}\n')
    return path + '.yaml'
