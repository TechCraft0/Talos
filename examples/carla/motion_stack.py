"""Low-speed CARLA planning from metric, ego-frame sensor observations.

Frame: x forward, y right, yaw positive toward y; metres, seconds, m/s.
No calls to simulator state or truth. The caller supplies odometry increments.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Observation:
    x: float
    y: float
    label: str | int
    confidence: float = 1.0
    radius: float = 0.6


@dataclass(frozen=True)
class Corridor:
    x: float
    left: float
    right: float


@dataclass(frozen=True)
class Track:
    id: int
    x: float
    y: float
    vx: float
    vy: float
    label: str | int
    confidence: float
    radius: float
    predicted: tuple[tuple[float, float, float], ...]


@dataclass(frozen=True)
class MotionResult:
    steer: float
    throttle: float
    brake: float
    target_speed: float
    path: tuple[tuple[float, float], ...]
    tracks: tuple[Track, ...]
    status: str


@dataclass
class _Tracked:
    id: int
    position: np.ndarray
    velocity: np.ndarray
    label: str | int
    confidence: float
    radius: float
    time_seen: float
    hits: int


class MotionStack:
    """Nearest-neighbour association, CV prediction and curve/speed planning."""

    def __init__(self, max_speed: float = 4.0, half_width: float = 0.95,
                 wheelbase: float = 2.85, max_steer_rad: float = 0.60,
                 near_corridor_limit: float = 5.0) -> None:
        if not all(math.isfinite(v) and v > 0.0 for v in
                   (max_speed, half_width, wheelbase, max_steer_rad, near_corridor_limit)):
            raise ValueError("Vehicle dimensions and limits must be finite and positive")
        self.max_speed = max_speed
        self.half_width = half_width
        self.wheelbase = wheelbase
        self.max_steer_rad = max_steer_rad
        self.near_corridor_limit = near_corridor_limit
        self._last = None
        self._tracks: list[_Tracked] = []
        self._next_id = 1
        self._steer = 0.0

    def _track(self, t, dt, observations, ego_delta) -> tuple[Track, ...]:
        dx, dy, yaw = ego_delta
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, s], [-s, c]])
        translation = np.array([dx, dy])
        self._tracks = [track for track in self._tracks if t - track.time_seen <= 0.60]
        valid = [ob for ob in observations
                 if all(math.isfinite(v) for v in (ob.x, ob.y, ob.confidence, ob.radius))
                 and ob.confidence > 0 and ob.radius > 0]
        points = [np.array([ob.x, ob.y]) for ob in valid]
        prior = [rotation @ (tr.position - translation) for tr in self._tracks]
        velocities = [rotation @ tr.velocity for tr in self._tracks]
        predicted = [pos + dt * velocity for pos, velocity in zip(prior, velocities)]
        pairs = []
        for i, tr in enumerate(self._tracks):
            for j, ob in enumerate(valid):
                if tr.label != ob.label:
                    continue
                distance = float(np.linalg.norm(predicted[i] - points[j]))
                gate = max(0.9, tr.radius + ob.radius) + 5.0 * dt
                if distance <= gate:
                    pairs.append((distance / gate, i, j))
        used_tracks, used_observations = set(), set()
        for _, i, j in sorted(pairs):
            if i in used_tracks or j in used_observations:
                continue
            tr, ob = self._tracks[i], valid[j]
            innovation = points[j] - predicted[i]
            tr.position = predicted[i] + innovation * .82
            gain = .22 if tr.hits > 1 else .48
            correction = gain * innovation / max(dt, .04)
            tr.velocity = velocities[i] + np.clip(correction, -5., 5.)
            tr.radius = .65 * tr.radius + .35 * ob.radius
            tr.confidence = .5 * tr.confidence + .5 * ob.confidence
            tr.time_seen, tr.hits = t, tr.hits + 1
            used_tracks.add(i)
            used_observations.add(j)
        for i, tr in enumerate(self._tracks):
            if i not in used_tracks:
                tr.position = predicted[i]
                tr.velocity = velocities[i]
        for j, ob in enumerate(valid):
            if j not in used_observations:
                self._tracks.append(_Tracked(self._next_id, points[j], np.zeros(2), ob.label,
                                             ob.confidence, ob.radius, t, 1))
                self._next_id += 1
        return tuple(Track(tr.id, *map(float, tr.position), *map(float, tr.velocity), tr.label,
                           tr.confidence, tr.radius,
                           tuple((h, float(tr.position[0] + h * tr.velocity[0]),
                                  float(tr.position[1] + h * tr.velocity[1]))
                                 for h in (0., .5, 1., 1.5, 2.)))
                     for tr in self._tracks)

    @staticmethod
    def _occupancy_points(occupancy, grid_origin, grid_resolution):
        if occupancy is None:
            return np.empty((0, 2))
        data = np.asarray(occupancy)
        if data.dtype == np.bool_:
            if data.ndim != 2 or not math.isfinite(grid_resolution) or grid_resolution <= 0:
                raise ValueError("Boolean occupancy requires a 2D grid and positive resolution")
            points = np.argwhere(data)
            return (points + .5) * grid_resolution + np.asarray(grid_origin)
        if data.ndim != 2 or data.shape[1] != 2:
            raise ValueError("Metric occupancy must be an Nx2 array")
        return data[np.isfinite(data).all(axis=1)]

    def _curve(self, xs, center, offset):
        # At x=0 pin the path to ego position with zero heading. Blend into
        # the observed centerline inside the first several metres.
        phase = np.clip(xs / 5.0, 0., 1.)
        blend = phase**2 * (3. - 2. * phase)
        drift = np.clip(xs / 8.0, 0., 1.)
        offset_blend = drift**2 * (3. - 2. * drift)
        return center * blend + offset * offset_blend

    def _clearance(self, xs, ys, speed, occupancy, tracks, occupancy_margin):
        half_width = self.half_width + .20
        free = float(xs[-1])
        if occupancy.size:
            ox, oy = occupancy.T
            lateral = np.interp(ox, xs, ys)
            hit = (ox > .15) & (ox <= free + 1.5) & (
                np.abs(oy - lateral) <= half_width + occupancy_margin
            )
            if np.any(hit):
                free = min(free, float(np.min(ox[hit])) - 1.5 - occupancy_margin)
        for tr in tracks:
            # Test uniformly spaced predicted samples against ego arrival windows.
            # Also keep the current occupancy fallback for unconfirmed targets.
            for h, x, y in tr.predicted:
                if x < -tr.radius or x > xs[-1] + tr.radius:
                    continue
                uncertainty = tr.radius + .20 * h
                lateral = float(np.interp(x, xs, ys))
                if abs(y - lateral) > half_width + uncertainty:
                    continue
                earliest = max(0., x - 1.5 - uncertainty)
                if h == 0. or earliest <= (max(speed, 1.) + 1.0) * (h + .5):
                    free = min(free, earliest)
        return max(0., free)

    def step(self, t: float, speed: float, observations: list[Observation],
             corridors: list[Corridor], occupancy: np.ndarray | None = None,
             ego_delta: tuple[float, float, float] = (0., 0., 0.),
             grid_origin: tuple[float, float] = (0., 0.),
             grid_resolution: float = .25) -> MotionResult:
        """Plan in ego frame. A boolean grid uses occupancy[x_index, y_index]."""
        if not all(math.isfinite(v) for v in (t, speed, *ego_delta)) or speed < 0:
            raise ValueError("Expected finite inputs and nonnegative forward speed")
        if self._last is not None and t <= self._last:
            raise ValueError("Timestamps must increase")
        elapsed = .05 if self._last is None else t - self._last
        dt = min(elapsed, .5)
        self._last = t
        tracks = self._track(t, dt, observations, ego_delta)
        # Intersect duplicate ranges and truncate at the first narrow/gapped
        # sample. Do not extrapolate a path beyond the observed corridor.
        merged = {}
        for row in corridors:
            if all(math.isfinite(v) for v in (row.x, row.left, row.right)) and row.x > 0:
                lo, hi = merged.get(row.x, (-math.inf, math.inf))
                merged[row.x] = max(lo, row.left), min(hi, row.right)
        sections = []
        margin = self.half_width + .20
        for x, (left, right) in sorted(merged.items()):
            previous_x = sections[-1][0] if sections else 0.
            max_gap = 4.0 if sections else self.near_corridor_limit
            if right - left < 2 * margin or x - previous_x > max_gap:
                break
            sections.append((x, left, right))
        if len(sections) < 2 or sections[-1][0] < 4:
            self._steer = 0.
            return MotionResult(0., 0., 1., 0., (), tracks, "no_drivable_corridor")

        sx, left, right = np.asarray(sections).T
        xs = np.linspace(0., min(24., float(sx[-1])), max(20, int(sx[-1] * 3)))
        low = np.interp(xs, sx, left) + margin
        high = np.interp(xs, sx, right) - margin
        center = (low + high) / 2
        # Only check outside the unobserved gap immediately in front of ego.
        observed = xs >= sx[0]
        points = self._occupancy_points(occupancy, grid_origin, grid_resolution)
        grid_margin = grid_resolution / 2 if occupancy is not None and np.asarray(occupancy).dtype == np.bool_ else 0.
        candidates = []
        for offset in (0., -.40, .40, -.80, .80, -1.20, 1.20, -1.60, 1.60, -2.00, 2.00):
            ys = self._curve(xs, center, offset)
            if np.any(ys[observed] < low[observed]) or np.any(ys[observed] > high[observed]):
                continue
            derivative = np.gradient(ys, xs)
            curvature = np.gradient(derivative, xs) / (1 + derivative * derivative)**1.5
            bend = float(np.max(np.abs(curvature)))
            if bend > math.tan(self.max_steer_rad) / self.wheelbase:
                continue
            clearance = self._clearance(xs, ys, speed, points, tracks, grid_margin)
            curve_speed = math.sqrt(1.5 / max(bend, .005))
            # Reaction margin and conservative forward braking budget.
            safe_speed = math.sqrt(2. * 1.6 * max(0., clearance - 2.0 - .30 * speed))
            target = min(self.max_speed, curve_speed, safe_speed)
            score = min(self.max_speed, safe_speed) - .45 * abs(offset) - .20 * bend
            candidates.append((score, target, clearance, ys))
        if not candidates:
            self._steer = 0.
            return MotionResult(0., 0., 1., 0., (), tracks, "no_feasible_curve")
        _, target, clearance, ys = max(candidates, key=lambda candidate: candidate[0])
        path = tuple((float(x), float(y)) for x, y in zip(xs, ys))
        lookahead = min(float(xs[-1]), max(3., 2. + .65 * speed))
        y = float(np.interp(lookahead, xs, ys))
        requested = math.atan2(2. * self.wheelbase * y, lookahead**2 + y**2) / self.max_steer_rad
        delta = float(np.clip(requested - self._steer, -2.4 * dt, 2.4 * dt))
        self._steer = float(np.clip(self._steer + delta, -1., 1.))
        status = "tracking_curve"
        throttle = float(np.clip(.34 * (target - speed), 0., .45))
        brake = float(np.clip(.50 * (speed - target), 0., .85))
        if target < .15 or clearance <= 1.0 + .30 * speed:
            throttle, brake, status = 0., 1., "obstacle_stop"
        elif target < self.max_speed - .01:
            status = "speed_limited"
        return MotionResult(self._steer, throttle, brake, target, path, tracks, status)
