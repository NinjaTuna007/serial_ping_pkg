"""Beacon position from ranges to known receivers: plane geometry, no ROS.

Receivers and ranges are worked in a local east/north plane (metres) about a
reference lat/lon; solutions come back as (lat, lon). Ranges here are
horizontal: the caller has already removed the beacon depth.
"""

import math

import numpy as np

from serial_ping_pkg.common.geo import enu_from_latlon, geodesic_m, offset_latlon


def circle_intersections(
    p1: tuple[float, float],
    r1: float,
    p2: tuple[float, float],
    r2: float,
) -> list[tuple[float, float]]:
    """Return up to two intersection points of two circles in the plane.

    ``p1``/``p2`` are (x, y); ``r1``/``r2`` are radii. If the circles do not
    intersect (too far apart, or one inside the other), returns the best single
    point on the baseline (the radical foot), duplicated, so the caller still
    gets an estimate. Returns an empty list only for concentric centres.
    """
    x1, y1 = p1
    x2, y2 = p2
    dx, dy = x2 - x1, y2 - y1
    d = math.hypot(dx, dy)
    if d == 0:
        return []
    ux, uy = dx / d, dy / d
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    mx, my = x1 + a * ux, y1 + a * uy
    h2 = r1 * r1 - a * a
    if h2 < 0:
        # Circles don't meet; fall back to the point on the line between them.
        return [(mx, my), (mx, my)]
    h = math.sqrt(h2)
    px, py = -uy, ux
    return [(mx + h * px, my + h * py), (mx - h * px, my - h * py)]


def multilaterate(
    anchors: list[tuple[float, float]],
    ranges: list[float],
    init: tuple[float, float],
    iters: int = 12,
    tol: float = 1e-3,
) -> tuple[float, float]:
    """Least-squares multilateration of a point from N>=2 range circles.

    ``anchors`` is a list of (x, y) anchor positions and ``ranges`` the measured
    range to each, all in a local planar (ENU) frame. Minimises
    ``sum_i (||x - anchor_i|| - range_i)^2`` with Gauss-Newton, seeded from
    ``init`` (which also resolves the two-point ambiguity for N == 2). Naturally
    uses ALL anchors, so accuracy improves as more receivers report.
    """
    P = np.asarray(anchors, dtype=float)
    r = np.asarray(ranges, dtype=float)
    x = np.asarray(init, dtype=float)
    for _ in range(iters):
        d = x - P                                   # (N, 2)
        dist = np.hypot(d[:, 0], d[:, 1])
        dist = np.where(dist < 1e-6, 1e-6, dist)
        res = dist - r                              # (N,)
        J = d / dist[:, None]                       # (N, 2)
        H = J.T @ J
        g = J.T @ res
        try:
            step = np.linalg.solve(H, -g)
        except np.linalg.LinAlgError:
            break
        x = x + step
        if math.hypot(step[0], step[1]) < tol:
            break
    return float(x[0]), float(x[1])


def pair_solutions(
    anchors: list[tuple[float, float]],
    ranges: list[float],
    lat0: float,
    lon0: float,
) -> list[tuple[float, float]]:
    """Both circle solutions of the best-separated receiver pair, as (lat, lon).

    The widest-separated pair has the strongest geometry; its two circle
    intersections seed the solver and (for 2 receivers) are the two candidate
    fixes. Returns 1 or 2 points, or [] if degenerate.
    """
    best, best_d = None, -1.0
    for i in range(len(anchors)):
        for j in range(i + 1, len(anchors)):
            d = math.hypot(anchors[i][0] - anchors[j][0], anchors[i][1] - anchors[j][1])
            if d > best_d:
                best_d, best = d, (i, j)
    if best is None:
        return []
    i, j = best
    sols = circle_intersections(anchors[i], ranges[i], anchors[j], ranges[j])
    if not sols:
        return []
    return [offset_latlon(lat0, lon0, e, n) for (e, n) in sols]


def refine(
    anchors: list[tuple[float, float]],
    ranges: list[float],
    seed: tuple[float, float],
    lat0: float,
    lon0: float,
) -> tuple[float, float]:
    """Least-squares fix over all anchors, started from ``seed``, as (lat, lon).

    Returns ``seed`` itself when the solver's answer fits the ranges worse.
    """
    start = enu_from_latlon(lat0, lon0, *seed)
    x, y = multilaterate(anchors, ranges, start)
    # Near-singular case: when two circles just miss, the seed is the radical
    # foot on the baseline, where both Jacobian rows are parallel and one
    # Gauss-Newton step can throw the point thousands of km across the
    # baseline. A refine is only kept if it fits the ranges better.
    if _squared_residuals(anchors, ranges, (x, y)) >= _squared_residuals(anchors, ranges, start):
        return seed
    return offset_latlon(lat0, lon0, x, y)


def _squared_residuals(
    anchors: list[tuple[float, float]],
    ranges: list[float],
    point: tuple[float, float],
) -> float:
    """Sum over anchors of (distance from ``point`` - measured range) squared, m^2."""
    return sum((math.hypot(point[0] - a[0], point[1] - a[1]) - r) ** 2 for a, r in zip(anchors, ranges))


# First-fix choice between two candidates, by the configured side.
_FIRST_FIX_PICKS = {
    'north': lambda geos: max(geos, key=lambda g: g[0]),
    'south': lambda geos: min(geos, key=lambda g: g[0]),
    'east': lambda geos: max(geos, key=lambda g: g[1]),
    'west': lambda geos: min(geos, key=lambda g: g[1]),
}
FIRST_FIX_SIDES = tuple(_FIRST_FIX_PICKS)


def pick_solution(
    geos: list[tuple[float, float]],
    previous: tuple[float, float] | None,
    first_fix_side: str,
) -> tuple[float, float]:
    """Choose one of 1-2 candidates without a motion model.

    The one nearest the previous fix, or, before there is one, the one on
    ``first_fix_side`` (one of ``FIRST_FIX_SIDES``).
    """
    if len(geos) == 1 or geos[0] == geos[1]:
        return geos[0]
    if previous is not None:
        return min(geos, key=lambda g: geodesic_m(*g, *previous))
    return _FIRST_FIX_PICKS[first_fix_side](geos)
