"""Range-only EKF that tracks the beacon from a single receiver. No ROS.

One receiver only constrains the beacon to a circle. Started from a known
position, a constant-velocity model plus each new range to the (possibly
moving) receiver keeps the estimate tracking. State x = [E, N, vE, vN] in a
fixed local east/north frame about the start position, metres and m/s.
Times are seconds on the caller's clock.
"""

import math

import numpy as np

from serial_ping_pkg.common.geo import enu_from_latlon, offset_latlon

# Floors that keep the step finite: a zero dt (two ranges stamped alike)
# would give a singular prediction, and a receiver exactly on the predicted
# beacon would divide by zero in the range Jacobian.
_MIN_DT_S = 1e-3
_MIN_PREDICTED_RANGE_M = 1e-3


class RangeOnlyEkf:
    """Constant-velocity EKF updated by horizontal ranges to one receiver at a time."""

    def __init__(
        self,
        range_std_m: float,
        init_pos_std_m: float,
        init_vel_std_mps: float,
        process_accel_std_mps2: float,
        max_speed_mps: float,
        max_dt_s: float,
    ) -> None:
        """``max_dt_s`` caps one prediction step, so a long gap cannot fling the estimate."""
        self.range_std_m = range_std_m
        self.init_pos_std_m = init_pos_std_m
        self.init_vel_std_mps = init_vel_std_mps
        self.process_accel_std_mps2 = process_accel_std_mps2
        self.max_speed_mps = max_speed_mps
        self.max_dt_s = max_dt_s
        self.reset()

    def reset(self) -> None:
        """Forget the state; ``started`` is False until ``start`` or ``snap_to``."""
        self._origin: tuple[float, float] | None = None   # (lat, lon) of the local frame
        self._state: np.ndarray | None = None              # [E, N, vE, vN]
        self._cov: np.ndarray | None = None                # 4x4
        self._t: float | None = None                       # s, last update

    @property
    def started(self) -> bool:
        """True once the filter has a position to start from."""
        return self._state is not None

    def start(self, origin: tuple[float, float], now: float) -> None:
        """Start at rest at ``origin`` (lat, lon) with the initial uncertainty."""
        self._init_at(origin)
        self._t = now

    def snap_to(self, latlon: tuple[float, float], now: float) -> None:
        """Move the position to a fix from several receivers, keeping the learnt velocity.

        Keeps the filter warm while triangulation works, so a drop to one
        receiver continues from the right place. Starts it if needed.
        """
        if self._state is None:
            self._init_at(latlon)
        else:
            e, n = enu_from_latlon(*self._origin, *latlon)
            self._state[0], self._state[1] = e, n
        self._t = now

    def step(
        self,
        receiver: tuple[float, float],
        horizontal_range_m: float,
        now: float,
    ) -> tuple[float, float, float, float]:
        """Predict to ``now``, correct with the range to ``receiver``; return (lat, lon, vE, vN).

        Raises ``RuntimeError`` before ``start`` or ``snap_to``.
        """
        if self._state is None:
            raise RuntimeError('RangeOnlyEkf.step before start: no position to predict from')
        dt = min(self.max_dt_s, max(_MIN_DT_S, now - self._t))

        # Predict: constant-velocity model with white-noise acceleration Q.
        F = np.array([[1.0, 0.0, dt, 0.0],
                      [0.0, 1.0, 0.0, dt],
                      [0.0, 0.0, 1.0, 0.0],
                      [0.0, 0.0, 0.0, 1.0]])
        x = F @ self._state
        q = self.process_accel_std_mps2 ** 2
        dt2, dt3, dt4 = dt * dt, dt * dt * dt / 2.0, dt * dt * dt * dt / 4.0
        Q = q * np.array([[dt4, 0.0, dt3, 0.0],
                          [0.0, dt4, 0.0, dt3],
                          [dt3, 0.0, dt2, 0.0],
                          [0.0, dt3, 0.0, dt2]])
        P = F @ self._cov @ F.T + Q

        # Update: range to the receiver (nonlinear; linearise about the prediction).
        rE, rN = enu_from_latlon(*self._origin, *receiver)
        dx, dy = x[0] - rE, x[1] - rN
        pred = max(_MIN_PREDICTED_RANGE_M, math.hypot(dx, dy))
        H = np.array([dx / pred, dy / pred, 0.0, 0.0])
        S = float(H @ P @ H) + self.range_std_m ** 2
        K = (P @ H) / S
        x = x + K * (horizontal_range_m - pred)
        P = (np.eye(4) - np.outer(K, H)) @ P

        # Clamp the estimated speed to the vehicle's budget.
        sp = math.hypot(x[2], x[3])
        if sp > self.max_speed_mps and sp > 0.0:
            scale = self.max_speed_mps / sp
            x[2], x[3] = x[2] * scale, x[3] * scale

        self._state, self._cov, self._t = x, P, now
        lat, lon = offset_latlon(*self._origin, x[0], x[1])
        return lat, lon, float(x[2]), float(x[3])

    def _init_at(self, origin: tuple[float, float]) -> None:
        self._origin = origin
        self._state = np.array([0.0, 0.0, 0.0, 0.0], dtype=float)
        p = self.init_pos_std_m ** 2
        v = self.init_vel_std_mps ** 2
        self._cov = np.diag([p, p, v, v]).astype(float)
