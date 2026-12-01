"""Two-hypothesis tracker that resolves the two-receiver mirror over time. No ROS.

Two circles meet in two points: the beacon and its mirror across the baseline
joining the two receivers. As the receivers move the baseline turns, so the
mirror jumps around while the beacon stays put or moves smoothly within its
speed budget. Both branches are propagated with a constant-velocity model and
scored by accumulated motion consistency; the ghost racks up large innovations
and over-speed steps and loses. A beacon-reported GPS, when present, strongly
favours the branch nearest it.

Positions are (lat, lon); velocities are m/s east and north; times are seconds
on whatever clock the caller uses, as long as it is one clock.
"""

import math
from dataclasses import dataclass

from serial_ping_pkg.common.geo import enu_from_latlon, geodesic_m, offset_latlon
from serial_ping_pkg.owtt_beacon.multilateration import FirstFixSide, pick_solution

# Weight kept on a branch's past cost each epoch, so old evidence fades.
_COST_DECAY = 0.6
# Cost weight on the squared metres a step goes past the speed budget.
_OVER_SPEED_WEIGHT = 4.0
# Cost added to every branch but the one nearest a reported GPS: large enough
# that one report decides the branch. Also what a branch spawned off a known
# track starts with (see track). It decays like any cost, so after ~18 epochs
# motion evidence decides again.
_SEED_PENALTY = 1.0e4
# A move further than this many times the speed budget is a jump, not motion.
# Used for a candidate that moved (its velocity is not believed) and for a
# pairing that would need one. 1.0, no margin for range noise: on the recorded
# golden run a margin of 1.5 let noisy near-cap candidate moves set the velocity
# again and gave back the velocity fix's gain (two-receiver max 3.18 -> 4.57 m).
_JUMP_FACTOR = 1.0
# Cost the non-preferred side starts with on a first two-candidate fix: enough
# to order the branches, small enough that the first real evidence overrules it.
_FIRST_FIX_SIDE_COST = 1.0
# The other branch takes the primary only when it is this much cheaper.
# One epoch of ordinary range noise is a few metres, and that squared stays
# under this, so two branches that both still fit do not trade places. A
# mirror jump or a missed candidate adds hundreds and takes over at once.
_PRIMARY_HOLD = 25.0
# Branches closer than this are one (converged): keep the cheaper.
_MERGE_DISTANCE_M = 3.0
# Three circles meet in one point: a single candidate from this many receivers
# is the beacon, with no mirror. A single candidate from two is the radical
# foot of two circles that just miss, still ambiguous.
_SETTLING_RECEIVERS = 3
# A branch left without a candidate for this many settled epochs since it last took one is retired:
# single-candidate epochs (three or more receivers) leave no mirror to track,
# and a stale branch kept frozen would pair badly when two candidates return,
# where the anchored spawn puts a fresh one on the actual mirror.
_RETIRE_AFTER_UNMATCHED_EPOCHS = 3


@dataclass
class _Hypothesis:
    """One branch: where it is, how it moves, and how badly it has fit so far."""

    lat: float
    lon: float
    v_east_mps: float
    v_north_mps: float
    t: float             # s, when it was last updated
    cost: float          # accumulated motion inconsistency, lower is better
    # Its last update had one candidate or a reported GPS: no mirror to confuse.
    unambiguous: bool = False
    # The candidate it followed last (lat, lon); its velocity comes from how
    # that moves. None until the first update, when it is where the branch was born.
    followed: tuple[float, float] | None = None
    # Settled single-candidate epochs, since this branch last took a candidate, in which the other branch took it.
    unmatched: int = 0


class MirrorTracker:
    """Keeps up to two branches and says which is the beacon and which the mirror."""

    def __init__(self, max_speed_mps: float, first_fix_side: FirstFixSide) -> None:
        """Track a beacon no faster than ``max_speed_mps``.

        The side orders the two branches of a first two-candidate fix (at start
        or after ``reset``) when there is nothing else to go on.
        """
        self.max_speed_mps = max_speed_mps
        self.first_fix_side = first_fix_side
        self._hyps: list[_Hypothesis] = []

    def reset(self) -> None:
        """Forget both branches; the next ``track`` starts fresh."""
        self._hyps = []

    def track(
        self,
        sols: list[tuple[float, float]],
        now: float,
        reported: tuple[float, float] | None,
        receiver_count: int,
    ) -> tuple[tuple[float, float], tuple[float, float] | None]:
        """Fold this epoch's 1-2 candidate fixes in; return (beacon, mirror or None).

        ``receiver_count`` is how many receivers' ranges made the candidates.
        The mirror is only returned when there are two candidates this epoch.
        """
        # Settled: no mirror this epoch. A reported GPS names the beacon; a
        # single candidate from three or more receivers has no mirror.
        settled = reported is not None or (len(sols) == 1 and receiver_count >= _SETTLING_RECEIVERS)
        # Last epoch's primary, so a slightly cheaper challenger does not take it.
        incumbent = self._hyps[0] if self._hyps else None
        if not self._hyps:
            # A first two-candidate fix has no history to choose by: the
            # configured side leads until evidence says otherwise.
            preferred = pick_solution(sols, None, self.first_fix_side) if len(sols) == 2 else None
            self._hyps = [
                self._new_hyp(s, now, cost=0.0 if preferred is None or s is preferred else _FIRST_FIX_SIDE_COST)
                for s in sols]
        else:
            # Read before this epoch's update overwrites it.
            known_track = len(self._hyps) == 1 and self._hyps[0].unambiguous
            self._associate_and_update(sols, now, settled)
            if len(self._hyps) == 2:
                kept = [h for h in self._hyps if h.unmatched < _RETIRE_AFTER_UNMATCHED_EPOCHS]
                self._hyps = kept or self._hyps[:1]
            # If we only had one hypothesis but now see two branches, spawn the
            # second so both are tracked from here on.
            if len(self._hyps) == 1 and len(sols) == 2:
                far = max(sols, key=lambda s: geodesic_m(*s, self._hyps[0].lat, self._hyps[0].lon))
                # Off a track that was unambiguous, the new branch is that
                # track's mirror: start it as far behind as a reported GPS
                # would put it. With a still baseline the mirror moves as
                # smoothly as the beacon, so motion alone may never tell them apart.
                self._hyps.append(self._new_hyp(
                    far, now, cost=self._hyps[0].cost + (_SEED_PENALTY if known_track else 1.0)))

        if reported is not None:
            best = min(self._hyps, key=lambda h: geodesic_m(h.lat, h.lon, *reported))
            for h in self._hyps:
                if h is not best:
                    h.cost += _SEED_PENALTY

        # Collapse near-duplicate hypotheses (the branches converged). A
        # branch left behind by single-candidate epochs does not move, so it
        # is retired by count above rather than merged here.
        if len(self._hyps) == 2 and geodesic_m(
                self._hyps[0].lat,
                self._hyps[0].lon,
                self._hyps[1].lat,
                self._hyps[1].lon) < _MERGE_DISTANCE_M:
            self._hyps.sort(key=lambda h: h.cost)
            self._hyps = self._hyps[:1]

        for h in self._hyps:
            h.unambiguous = settled

        self._keep_primary(incumbent)
        primary = (self._hyps[0].lat, self._hyps[0].lon)
        mirror = None
        if len(self._hyps) > 1 and len(sols) == 2:
            mirror = (self._hyps[1].lat, self._hyps[1].lon)
        return primary, mirror

    def primary_velocity(self) -> tuple[float, float]:
        """East and north velocity (m/s) of the winning branch; (0, 0) before any."""
        if not self._hyps:
            return 0.0, 0.0
        return self._hyps[0].v_east_mps, self._hyps[0].v_north_mps

    @staticmethod
    def _new_hyp(latlon: tuple[float, float], now: float, cost: float) -> _Hypothesis:
        return _Hypothesis(lat=latlon[0], lon=latlon[1], v_east_mps=0.0, v_north_mps=0.0, t=now, cost=cost)

    def _keep_primary(self, incumbent: _Hypothesis | None) -> None:
        """Order branches by cost, but leave the incumbent first when it still fits.

        ``incumbent`` is last epoch's primary. A challenger only a little
        cheaper is one noisy epoch, not a new beacon. A branch that missed a
        settled candidate does not get that protection: the miss is the evidence.
        """
        self._hyps.sort(key=lambda h: h.cost)
        # Identity, not equality: two branches can sit on the same numbers.
        if (incumbent is None or not any(h is incumbent for h in self._hyps)
                or len(self._hyps) < 2 or self._hyps[0] is incumbent
                or incumbent.unmatched):
            return
        if incumbent.cost - self._hyps[0].cost < _PRIMARY_HOLD:
            self._hyps = [incumbent] + [h for h in self._hyps if h is not incumbent]

    def _associate_and_update(self, sols: list[tuple[float, float]], now: float, settled: bool) -> None:
        # Pair branches with candidates from where each branch predicts itself to be.
        preds = [self._predict(h, now) for h in self._hyps]
        if len(self._hyps) == 2 and len(sols) == 2:
            ident = [(0, 0), (1, 1)]
            swap = [(0, 1), (1, 0)]
            ident_jumps = self._jumps(ident, sols, now)
            swap_jumps = self._jumps(swap, sols, now)
            # Fewer jumps wins, whatever the distances add up to: one far-off
            # branch can make the swap's total the smaller while it moves the
            # near branch onto the mirror.
            if ident_jumps != swap_jumps:
                pairs = ident if ident_jumps < swap_jumps else swap
            elif ident_jumps == 2:
                # Neither branch can reach either candidate, so both pairings
                # jump and the lost branch's distance decides the total. The
                # leader (index 0) keeps the candidate it is closer to.
                lead_ident = geodesic_m(*preds[0], *sols[0])
                lead_swap = geodesic_m(*preds[0], *sols[1])
                pairs = ident if lead_ident <= lead_swap else swap
            else:
                ident_total = geodesic_m(*preds[0], *sols[0]) + geodesic_m(*preds[1], *sols[1])
                swap_total = geodesic_m(*preds[0], *sols[1]) + geodesic_m(*preds[1], *sols[0])
                pairs = ident if ident_total <= swap_total else swap
        elif len(self._hyps) == 2 and len(sols) == 1:
            # One candidate (three receivers, or two circles that just miss)
            # belongs to one branch. Pulling the other onto it too would drag
            # the mirror branch across the baseline, so it stays where it was
            # and predicts on from there. It is still charged its miss, as a
            # matched branch is charged its innovation: otherwise a frozen
            # cost could keep a stale mirror primary through unambiguous fixes.
            nearer = min(range(2), key=lambda i: geodesic_m(*preds[i], *sols[0]))
            other = self._hyps[1 - nearer]
            other.cost = _COST_DECAY * other.cost + geodesic_m(*preds[1 - nearer], *sols[0]) ** 2
            # Only a settled epoch says there is no mirror: a radical foot
            # from two receivers is no evidence against the other branch.
            if settled:
                other.unmatched += 1
            pairs = [(nearer, 0)]
        else:
            pairs = [(i, min(range(len(sols)), key=lambda j: geodesic_m(*preds[i], *sols[j])))
                     for i in range(len(self._hyps))]
        for hi, sj in pairs:
            self._update_hyp(self._hyps[hi], preds[hi], sols[sj], now)

    def _jumps(self, pairs: list[tuple[int, int]], sols: list[tuple[float, float]], now: float) -> int:
        """How many of ``pairs`` hand a branch a candidate it cannot reach in time."""
        return sum(not self._reachable(hi, sols[sj], now) for hi, sj in pairs)

    def _reachable(self, index: int, cand: tuple[float, float], now: float) -> bool:
        """True when branch ``index`` can get to ``cand`` by ``now`` without a jump."""
        h = self._hyps[index]
        budget = self.max_speed_mps * max(1e-3, now - h.t)
        return geodesic_m(h.lat, h.lon, *cand) <= _JUMP_FACTOR * budget

    def _update_hyp(
        self,
        h: _Hypothesis,
        pred: tuple[float, float],
        cand: tuple[float, float],
        now: float,
    ) -> None:
        dt = max(1e-3, now - h.t)
        innov = geodesic_m(*pred, *cand)
        step = geodesic_m(h.lat, h.lon, *cand)
        over = max(0.0, step - self.max_speed_mps * dt)
        h.cost = _COST_DECAY * h.cost + innov * innov + _OVER_SPEED_WEIGHT * over * over
        # Move toward the candidate, clamped to the max-speed step.
        ce, cn = enu_from_latlon(h.lat, h.lon, *cand)
        dist = math.hypot(ce, cn)
        max_dist = self.max_speed_mps * dt
        if dist > max_dist and dist > 0.0:
            scale = max_dist / dist
            ce, cn = ce * scale, cn * scale
        new_lat, new_lon = offset_latlon(h.lat, h.lon, ce, cn)
        # Velocity from how the followed candidate moved, not from the
        # branch's own step: after a clamped step the branch is still catching
        # up, and its step is always the full budget, so it would read as the
        # top speed whatever the beacon does. A candidate that moved faster
        # than the budget jumped (a mirror swap, a bad-geometry epoch); that is
        # not motion either, so the velocity stays as it was.
        followed = h.followed if h.followed is not None else (h.lat, h.lon)
        fe, fn = enu_from_latlon(*followed, *cand)
        if math.hypot(fe, fn) <= _JUMP_FACTOR * max_dist:
            h.v_east_mps, h.v_north_mps = fe / dt, fn / dt
        h.followed = cand
        h.unmatched = 0
        h.lat, h.lon, h.t = new_lat, new_lon, now

    @staticmethod
    def _predict(h: _Hypothesis, now: float) -> tuple[float, float]:
        dt = max(0.0, now - h.t)
        return offset_latlon(h.lat, h.lon, h.v_east_mps * dt, h.v_north_mps * dt)
