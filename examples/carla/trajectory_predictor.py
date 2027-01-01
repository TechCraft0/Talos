"""Metric multi-hypothesis prediction for tracked traffic participants.

All observations must be expressed in a single Cartesian coordinate frame.
Hypothesis confidences are heuristic ranking weights, not probabilities
calibrated on held-out data. Consumers should retain alternative hypotheses.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class TrajectorySample:
    t: float
    x: float
    y: float


@dataclass(frozen=True)
class PredictionPoint:
    dt: float
    x: float
    y: float
    sigma: float


@dataclass(frozen=True)
class Hypothesis:
    mode: str
    confidence: float
    points: tuple[PredictionPoint, ...]


def _fit_velocity(rows):
    times = rows[:, 0] - rows[-1, 0]
    positions = rows[:, 1:] - rows[-1, 1:]
    times -= np.mean(times)
    denominator = times @ times
    if denominator <= 1e-9:
        return np.zeros(2)
    return times @ positions / denominator


def _estimate(rows):
    """Compare recent and older local velocity fits to estimate motion."""
    current = _fit_velocity(rows)
    acceleration = yaw_rate = 0.0
    if len(rows) >= 5 and rows[-1, 0] - rows[0, 0] >= .36:
        split = int(np.searchsorted(rows[:, 0], rows[-1, 0] - .35))
        split = min(max(split, 2), len(rows) - 2)
        old, recent = rows[:split], rows[split:]
        prior = _fit_velocity(old)
        current = _fit_velocity(recent)
        old_speed, speed = np.linalg.norm(prior), np.linalg.norm(current)
        interval = np.mean(recent[:, 0]) - np.mean(old[:, 0])
        acceleration = float(np.clip((speed - old_speed) / interval, -5.0, 3.0))
        if min(old_speed, speed) > .40:
            old_heading = math.atan2(prior[1], prior[0])
            heading = math.atan2(current[1], current[0])
            angle = math.atan2(math.sin(heading - old_heading), math.cos(heading - old_heading))
            yaw_rate = float(np.clip(angle / interval, -1.25, 1.25))
            # Regression estimates heading at the recent window's midpoint.
            age = rows[-1, 0] - np.mean(recent[:, 0])
            corrected_heading = heading + yaw_rate * age
            speed = max(0., speed + acceleration * age)
            current = np.array([math.cos(corrected_heading), math.sin(corrected_heading)]) * speed
    return current, acceleration, yaw_rate


def predict_trajectory(history, *, horizon=3.0, step=.2):
    """Return timed metric hypotheses, or an empty tuple for empty history."""
    if not (math.isfinite(horizon) and math.isfinite(step) and 0 < step <= horizon <= 10
            and horizon / step <= 500):
        raise ValueError("Require 0 < step <= horizon <= 10 and at most 500 intervals")
    rows = np.array([(item.t, item.x, item.y) for item in history], dtype=float)
    if not len(rows):
        return ()
    if not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError("History must be finite and strictly chronological")
    # Stale observations across an occlusion must not create a long false trend.
    gaps = np.where(np.diff(rows[:, 0]) > .55)[0]
    if gaps.size:
        rows = rows[gaps[-1] + 1:]
    rows = rows[rows[:, 0] >= rows[-1, 0] - 1.1]
    velocity, acceleration, yaw_rate = _estimate(rows)
    speed = float(np.linalg.norm(velocity))
    direction = math.atan2(velocity[1], velocity[0])
    if speed < .2:
        modes = [("stationary", 1., 0., 0.)]
    elif abs(yaw_rate) >= .12 or abs(acceleration) >= .45:
        modes = [("measured_dynamics", .58, acceleration, yaw_rate),
                 ("constant_velocity", .27, 0., 0.),
                 ("braking", .15, min(acceleration, -2.), yaw_rate)]
    else:
        modes = [("constant_velocity", .65, 0., 0.), ("braking", .35, -2., 0.)]
    times = np.linspace(0., horizon, math.ceil(horizon / step) + 1)
    output = []
    for mode, weight, accel, turn in modes:
        x, y = rows[-1, 1:]
        points = [PredictionPoint(0., float(x), float(y), .25)]
        initial_speed = 0. if mode == "stationary" else speed
        for t0, t1 in zip(times[:-1], times[1:]):
            tm = (t0 + t1) / 2
            # Do not reverse under braking. Decay acceleration over time so
            # measured short-term acceleration is not extrapolated indefinitely.
            v = max(0., initial_speed + accel * (1.5 * -math.expm1(-tm / 1.5)
                                                    if accel >= 0 else tm))
            heading = direction + turn * tm
            x += v * math.cos(heading) * (t1 - t0)
            y += v * math.sin(heading) * (t1 - t0)
            sigma = .25 + .17 * t1 + (.055 if len(rows) >= 5 else .13) * t1**2
            points.append(PredictionPoint(float(t1), float(x), float(y), float(sigma)))
        output.append(Hypothesis(mode, weight, tuple(points)))
    return tuple(output)


class EgoPredictionHistory:
    """Maintain track observations in the latest ego frame using odometry.

    delta is (dx, dy, heading change), expressed in the previous ego frame.
    Pass observations that were actually measured at this timestamp; feeding
    tracker coasted positions here would make predictions reinforce themselves.
    """

    def __init__(self):
        self.last_t = None
        self.samples = {}

    def update(self, t, observations, delta=(0., 0., 0.)):
        """Accept iterable of (track_id, x, y), and return hypotheses by ID."""
        observations = tuple(observations)
        dx, dy, yaw = delta
        if not all(math.isfinite(v) for v in (t, dx, dy, yaw)):
            raise ValueError("Timestamp and odometry delta must be finite")
        if self.last_t is not None and t <= self.last_t:
            raise ValueError("History frames must be strictly chronological")
        if any(not (math.isfinite(x) and math.isfinite(y)) for _, x, y in observations):
            raise ValueError("Measured positions must be finite")
        if len({identifier for identifier, _, _ in observations}) != len(observations):
            raise ValueError("Each track may be observed once per frame")
        self.last_t = t
        c, s = math.cos(yaw), math.sin(yaw)
        updated = {}
        for identifier, history in self.samples.items():
            if t - history[-1].t > .55:
                continue
            updated[identifier] = [
                TrajectorySample(p.t, c * (p.x - dx) + s * (p.y - dy),
                                 -s * (p.x - dx) + c * (p.y - dy))
                for p in history if t - p.t <= 1.1
            ]
        for identifier, x, y in observations:
            updated.setdefault(identifier, []).append(TrajectorySample(t, x, y))
        self.samples = updated
        return {identifier: predict_trajectory(history)
                for identifier, history in updated.items() if history[-1].t == t}
