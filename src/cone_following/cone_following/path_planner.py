"""
path_planner.py
───────────────
Converts a list of cone centroids (in base_link: x=forward, y=left) into a
normalised steering command using a Pure Pursuit look-ahead strategy.

Improvements over a basic Pure Pursuit:
  - Adaptive look-ahead: scales with speed for smoother high-speed driving
  - Curvature-based speed: exponential slow-down proportional to path curvature
  - Steering smoothing: exponential filter to avoid jerky oscillations

Pure Pursuit steering formula
──────────────────────────────
  δ = arctan(2 * L * sin(α) / ld)

  L  = wheel_base (metres)
  α  = angle from vehicle forward to the target point
  ld = look-ahead distance (metres)

steer_norm = δ / max_steer_rad ∈ [-1, 1]
  +1 → full right
  -1 → full left
"""

import math
import time
from dataclasses import dataclass, field


@dataclass
class PlannerResult:
    steer_norm: float    # normalised [-1, +1]; +1 = full right
    should_stop: bool    # True when course appears finished
    target_x: float = 0.0
    target_y: float = 0.0
    left_cones: list = field(default_factory=list)
    right_cones: list = field(default_factory=list)
    curvature: float = 0.0  # estimated path curvature (1/m)


class PathPlanner:
    """Stateful planner — maintains no-cone timer and steering filter."""

    def __init__(self, params: dict):
        self.p = params
        self._last_cone_time: float | None = None
        self._max_steer_rad: float = math.radians(params['max_steer_deg'])
        self._prev_steer: float = 0.0
        self._current_speed: float = 0.0

    def reset(self):
        """Reset the no-cone timer. Call when entering FOLLOWING state."""
        self._last_cone_time = time.monotonic()
        self._prev_steer = 0.0

    def set_speed(self, speed: float):
        """Update current speed for adaptive look-ahead calculation."""
        self._current_speed = speed

    def update(self, centroids: list[tuple[float, float]]) -> PlannerResult:
        left, right = self._classify(centroids)

        if left or right:
            self._last_cone_time = time.monotonic()

        if self._last_cone_time is None:
            should_stop = False
        else:
            no_cone_elapsed = time.monotonic() - self._last_cone_time
            should_stop = no_cone_elapsed >= self.p['no_cone_stop_sec']

        if should_stop:
            return PlannerResult(steer_norm=0.0, should_stop=True)

        steer_raw, tx, ty, curvature = self._compute_steering(left, right)

        # Exponential steering filter for smooth transitions
        alpha = self.p.get('steer_filter_alpha', 0.4)
        steer_norm = alpha * steer_raw + (1.0 - alpha) * self._prev_steer
        steer_norm = float(max(-1.0, min(1.0, steer_norm)))
        self._prev_steer = steer_norm

        return PlannerResult(
            steer_norm=steer_norm,
            should_stop=False,
            target_x=tx,
            target_y=ty,
            left_cones=left,
            right_cones=right,
            curvature=curvature,
        )

    # ── private helpers ──────────────────────────────────────────────────────

    def _adaptive_look_ahead(self) -> float:
        """Look further ahead at high speed, closer at low speed."""
        base = self.p['look_ahead_dist']
        gain = self.p.get('look_ahead_speed_gain', 0.5)
        return base + gain * self._current_speed

    def _classify(self, centroids):
        left, right = [], []
        for (cx, cy) in centroids:
            if cx < 0.3:
                continue
            if cy > 0.0:
                left.append((cx, cy))
            else:
                right.append((cx, cy))
        return left, right

    def _compute_steering(self, left, right):
        """Return (steer_norm, target_x, target_y, curvature)."""
        ld = self._adaptive_look_ahead()

        if left and right:
            tx, ty = self._midline_target(left, right, ld)
        elif left:
            nearest_l = min(left, key=lambda c: c[0])
            margin = self.p['single_wall_margin']
            tx = nearest_l[0]
            ty = nearest_l[1] - margin
        elif right:
            nearest_r = min(right, key=lambda c: c[0])
            margin = self.p['single_wall_margin']
            tx = nearest_r[0]
            ty = nearest_r[1] + margin
        else:
            return 0.0, ld, 0.0, 0.0

        # Curvature from Pure Pursuit geometry: κ = 2|y| / d²
        d_sq = tx * tx + ty * ty
        curvature = (2.0 * abs(ty) / d_sq) if d_sq > 0.01 else 0.0

        steer_norm = self._pure_pursuit(tx, ty, ld)
        return steer_norm, tx, ty, curvature

    def _midline_target(self, left, right, ld):
        """Find the midline point closest to the look-ahead circle."""
        left_sorted = sorted(left, key=lambda c: c[0])
        right_sorted = sorted(right, key=lambda c: c[0])

        midpoints = []
        for lx, ly in left_sorted:
            best_r = min(right_sorted, key=lambda c: abs(c[0] - lx))
            mx = (lx + best_r[0]) / 2.0
            my = (ly + best_r[1]) / 2.0
            midpoints.append((mx, my))

        if not midpoints:
            return ld, 0.0

        def dist_err(mp):
            d = math.hypot(mp[0], mp[1])
            return abs(d - ld)

        return min(midpoints, key=dist_err)

    def _pure_pursuit(self, tx: float, ty: float, ld: float) -> float:
        alpha = math.atan2(ty, tx)
        L = self.p['wheel_base']
        delta = math.atan2(2.0 * L * math.sin(alpha), ld)
        # Negate: positive delta (target left) → negative steer_norm (PX4 -1=left)
        steer_norm = -delta / self._max_steer_rad
        return float(max(-1.0, min(1.0, steer_norm)))
