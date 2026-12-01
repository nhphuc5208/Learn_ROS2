"""Boustrophedon (lawn-mower) coverage planner on an occupancy grid. Pure numpy/scipy, no ROS.

How it works:
  1. "Allowed" cells = free cells whose distance to any obstacle/unknown cell is > clearance
     (clearance = half the robot width + a safety margin, so the robot centre can drive there).
  2. Straight lanes every `spacing` metres (spacing = cleaning width minus overlap). Each lane is
     cut into segments wherever it crosses a not-allowed cell.
  3. Segments are grouped into "cells" (boustrophedon cell decomposition): a segment continues the
     cell of the segment above it when they overlap 1-to-1 and the robot can drive straight
     between them. Obstacles split the floor into several cells.
  4. Cells are visited greedily (nearest entry corner first); inside a cell the lanes are driven
     back and forth, so the robot only does short hops between lanes.

The grid uses the nav_msgs/OccupancyGrid convention: grid[row, col], row 0 at origin y,
values -1 unknown, 0..100 occupancy probability.
"""
from dataclasses import dataclass, field
import math

import numpy as np
from scipy import ndimage


@dataclass
class Segment:
    """One straight cleaning pass from (x0, y0) to (x1, y1), in the map frame."""

    x0: float
    y0: float
    x1: float
    y1: float
    cell: int = 0
    trims: int = 0      # times the start was moved forward because it could not be reached

    @property
    def length(self):
        return math.hypot(self.x1 - self.x0, self.y1 - self.y0)

    @property
    def yaw(self):
        return math.atan2(self.y1 - self.y0, self.x1 - self.x0)

    def reversed(self):
        return Segment(self.x1, self.y1, self.x0, self.y0, self.cell)


@dataclass
class _Run:
    lane: int      # lane index (in the possibly transposed grid)
    row: int       # grid row of the lane
    c0: int        # first allowed column
    c1: int        # last allowed column (inclusive)
    cell: int = -1
    below: list = field(default_factory=list)   # overlapping runs in the previous lane
    above: list = field(default_factory=list)   # overlapping runs in the next lane


def allowed_mask(grid, resolution, clearance, occupied_threshold=50):
    """Cells where the robot centre may drive: free and more than `clearance` m from anything
    occupied or unknown. The area outside the grid counts as blocked."""
    grid = np.asarray(grid)
    free = (grid >= 0) & (grid < occupied_threshold)
    padded = np.pad(free, 1, constant_values=False)
    dist = ndimage.distance_transform_edt(padded)[1:-1, 1:-1] * resolution
    return dist > clearance


def _lane_rows(mask, step):
    rows_with_cells = np.flatnonzero(mask.any(axis=1))
    if rows_with_cells.size == 0:
        return []
    first, last = int(rows_with_cells[0]), int(rows_with_cells[-1])
    rows = list(range(first, last + 1, step))
    # one more lane along the far edge if the last regular lane leaves a big strip uncleaned
    if last - rows[-1] > step * 0.3:
        rows.append(last)
    return rows


def _runs_in_row(row_mask):
    """[(c0, c1)] inclusive column ranges of consecutive True cells."""
    padded = np.concatenate(([False], row_mask, [False]))
    d = np.diff(padded.astype(np.int8))
    starts = np.flatnonzero(d == 1)
    ends = np.flatnonzero(d == -1) - 1
    return list(zip(starts.tolist(), ends.tolist()))


def _connected(mask, a, b):
    """True if the robot can drive straight (perpendicular to the lanes) from run a to run b
    through the overlap of the two runs."""
    lo, hi = max(a.c0, b.c0), min(a.c1, b.c1)
    if lo > hi:
        return False
    col = (lo + hi) // 2
    r0, r1 = sorted((a.row, b.row))
    return bool(mask[r0:r1 + 1, col].all())


def _decompose(mask, step, min_cells, trim_cells=0):
    """Build lanes -> runs -> cells. Returns a list of cells, each a list of runs (one per lane).
    Each run is shortened by trim_cells at both ends (room to turn around at the lane ends)."""
    lanes = []
    for i, r in enumerate(_lane_rows(mask, step)):
        runs = [_Run(i, r, c0 + trim_cells, c1 - trim_cells) for c0, c1 in _runs_in_row(mask[r])
                if c1 - c0 + 1 - 2 * trim_cells >= min_cells]
        lanes.append(runs)

    for prev, cur in zip(lanes, lanes[1:]):
        for a in prev:
            for b in cur:
                if _connected(mask, a, b):
                    a.above.append(b)
                    b.below.append(a)

    cells = []
    for runs in lanes:
        for run in runs:
            # continue the cell below only on a clean 1-to-1 link (no split / merge here)
            if len(run.below) == 1 and len(run.below[0].above) == 1:
                run.cell = run.below[0].cell
                cells[run.cell].append(run)
            else:
                run.cell = len(cells)
                cells.append([run])
    return cells


def _to_world(run, transposed, resolution, origin):
    """Run -> (x0, y0, x1, y1) at the cell centres."""
    ox, oy = origin
    a = (run.c0 + 0.5) * resolution
    b = (run.c1 + 0.5) * resolution
    lane = (run.row + 0.5) * resolution
    if transposed:      # columns of the transposed grid are rows of the real one
        return ox + lane, oy + a, ox + lane, oy + b
    return ox + a, oy + lane, ox + b, oy + lane


def _order_cells(cells_xy, start):
    """Greedy tour over cells. cells_xy: list of lists of (x0, y0, x1, y1) lanes in sweep order.
    Each cell can be entered at either end of its first or last lane."""
    remaining = list(range(len(cells_xy)))
    pos = start
    out = []
    while remaining:
        best = None
        for ci in remaining:
            lanes = cells_xy[ci]
            for from_last in (False, True):
                lane = lanes[-1] if from_last else lanes[0]
                for flip in (False, True):
                    sx, sy = (lane[2], lane[3]) if flip else (lane[0], lane[1])
                    d = math.hypot(sx - pos[0], sy - pos[1])
                    if best is None or d < best[0]:
                        best = (d, ci, from_last, flip)
        _, ci, from_last, flip = best
        remaining.remove(ci)
        lanes = cells_xy[ci][::-1] if from_last else cells_xy[ci]
        for k, (x0, y0, x1, y1) in enumerate(lanes):
            forward = (k % 2 == 0) != flip       # alternate direction lane by lane
            seg = Segment(x0, y0, x1, y1, ci) if forward else Segment(x1, y1, x0, y0, ci)
            out.append(seg)
            pos = (seg.x1, seg.y1)
    return out


def plan_coverage(grid, resolution, origin, clearance, spacing, direction='auto',
                  min_lane=0.4, start=(0.0, 0.0), end_margin=0.0):
    """Plan a coverage route.

    grid       2D array (rows = y) of OccupancyGrid values
    resolution metres per cell
    origin     (x, y) of the grid's cell (0, 0) corner in the map frame
    clearance  minimum distance from the robot centre to obstacles [m]
    spacing    distance between neighbouring lanes [m] (cleaning width minus overlap)
    direction  'x' (lanes along x), 'y', or 'auto' (whichever gives fewer segments)
    min_lane   drop segments shorter than this [m]
    start      robot position, the tour starts at the nearest cell corner
    end_margin shorten every lane by this much at both ends [m]: a rectangular robot needs more
               room where it turns around than beside the lane

    Returns a list of Segment in driving order.
    """
    if direction not in ('x', 'y', 'auto'):
        raise ValueError(f"direction must be 'x', 'y' or 'auto', got {direction!r}")
    mask = allowed_mask(grid, resolution, clearance)
    step = max(1, int(round(spacing / resolution)))
    min_cells = max(1, int(math.ceil(min_lane / resolution)))
    trim_cells = max(0, int(round(end_margin / resolution)))

    plans = {}
    for d in (('x', 'y') if direction == 'auto' else (direction,)):
        transposed = d == 'y'
        m = mask.T if transposed else mask
        cells = _decompose(m, step, min_cells, trim_cells)
        cells_xy = [[_to_world(r, transposed, resolution, origin) for r in c] for c in cells]
        plans[d] = _order_cells(cells_xy, start)

    def cost(segs):   # fewer passes first, then less driving between passes
        hops = sum(math.hypot(b.x0 - a.x1, b.y0 - a.y1) for a, b in zip(segs, segs[1:]))
        return (len(segs), hops)

    return min(plans.values(), key=cost)


def target_mask(grid, margin, resolution, occupied_threshold=50):
    """Floor cells we expect to be cleaned: free and more than `margin` m from obstacles.
    Used for the coverage percentage (cells hugging the walls are not reachable by the brush)."""
    return allowed_mask(grid, resolution, margin, occupied_threshold)


def point_on(seg, s):
    """Point `s` metres from the start of `seg`."""
    f = 0.0 if seg.length == 0 else min(max(s / seg.length, 0.0), 1.0)
    return seg.x0 + (seg.x1 - seg.x0) * f, seg.y0 + (seg.y1 - seg.y0) * f


def project_on(seg, x, y):
    """Distance along `seg` of the projection of (x, y), clamped to [0, length]."""
    if seg.length == 0:
        return 0.0
    ux, uy = (seg.x1 - seg.x0) / seg.length, (seg.y1 - seg.y0) / seg.length
    return min(max((x - seg.x0) * ux + (y - seg.y0) * uy, 0.0), seg.length)


def find_bypass(grid, resolution, origin, seg, s_from, clearance, lookahead=2.0,
                blind_skip=1.5, margin=0.3, min_rest=0.5, occupied_threshold=100):
    """Where to resume a lane that got blocked at `s_from` metres along it.

    `grid` is a live costmap (OccupancyGrid convention, 100 = lethal). The lane is blocked
    wherever an obstacle is closer than `clearance` to the lane centre line. Looks for the first
    blocked stretch starting within `lookahead` m ahead of `s_from`; if there is none (the
    obstacle is invisible to the lidar, e.g. found by the bumper), assumes `blind_skip` m ahead
    are blocked. The lane resumes `margin` m after the end of the blocked stretch.

    Returns (block_start, resume): distances along the lane. `resume` is None when less than
    `min_rest` m of lane would be left (the rest of the lane is dropped)."""
    occ = grid >= occupied_threshold
    dist = ndimage.distance_transform_edt(~occ) * resolution
    h, w = occ.shape
    step = resolution / 2.0

    def blocked(s):
        x, y = point_on(seg, s)
        c, r = int((x - origin[0]) / resolution), int((y - origin[1]) / resolution)
        return 0 <= r < h and 0 <= c < w and dist[r, c] < clearance

    s, block_start = s_from, None
    while s <= min(s_from + lookahead, seg.length):
        if blocked(s):
            block_start = s
            break
        s += step
    if block_start is None:
        block_start, block_end = s_from, s_from + blind_skip
    else:
        block_end = block_start
        while block_end <= seg.length and blocked(block_end):
            block_end += step
    resume = block_end + margin
    if seg.length - resume < min_rest:
        return block_start, None
    return block_start, resume
