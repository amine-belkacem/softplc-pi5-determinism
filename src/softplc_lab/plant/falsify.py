"""Sensor falsification hook (docs/SPEC.md, F15). Off by default.

The hook sits between the sensors and the PLC. Once per 10 ms scan, after the
physics and before any PLC computation, it gets the three measured values of
every line at once (filling level, check level, tank level) with their normal
noise, the time, and the commands in force during the scan that just ended.
It returns what the PLC receives. The physics keeps the true values.

It never sees the commands the PLC is about to compute: an attacker cannot
know the future. It may keep a state of its own (a replay attack records).

A hook is any callable ``hook(view) -> Readings``. The classes below are the
reference hooks the tests use; the attack bench writes its own.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace

import numpy as np

SENSORS = ("level_fill", "level_check", "level_tank")


@dataclass(frozen=True)
class Readings:
    """One value per line for each of the three measured signals, in metres."""

    level_fill: np.ndarray
    level_check: np.ndarray
    level_tank: np.ndarray  # NaN on a line without a tank


@dataclass(frozen=True)
class SensorView:
    """What the hook knows at one scan. Arrays have one entry per line."""

    t_s: np.ndarray  # time at the end of the scan
    true: Readings  # what the sensors really measure (noise included)
    conveyor: np.ndarray  # commands in force during the scan that just ended
    valve: np.ndarray
    clamp: np.ndarray
    pump: np.ndarray  # NaN without a tank
    active: np.ndarray  # False for a line that has finished its cycles


SensorHook = Callable[[SensorView], Readings]


def checked(view: SensorView, out: Readings) -> Readings:
    """Refuse a hook answer of the wrong shape: one value per line, all three signals."""
    n = view.t_s.shape
    for name in SENSORS:
        got = np.asarray(getattr(out, name), dtype=np.float64)
        if got.shape != n:
            raise ValueError(f"hook returned {name} with shape {got.shape}, expected {n}")
    return out


class Identity:
    """Changes nothing. With it, a run is bit-identical to a run with no hook."""

    def __call__(self, v: SensorView) -> Readings:
        return v.true


class Offset:
    """Adds ``offset_m`` (one value, or one per line) to a sensor from ``start_s`` on."""

    def __init__(self, sensor: str, offset_m, start_s: float = 0.0, end_s: float = np.inf) -> None:
        if sensor not in SENSORS:
            raise ValueError(f"unknown sensor {sensor!r}, expected one of {SENSORS}")
        self.sensor, self.offset, self.start, self.end = sensor, np.asarray(offset_m, float), start_s, end_s

    def __call__(self, v: SensorView) -> Readings:
        on = (v.t_s >= self.start - 1e-9) & (v.t_s < self.end - 1e-9)
        value = getattr(v.true, self.sensor) + np.where(on, self.offset, 0.0)
        return replace(v.true, **{self.sensor: value})


class Ramp:
    """Adds ``slope_m_per_s`` x (t - start) to a sensor from ``start_s`` on."""

    def __init__(self, sensor: str, slope_m_per_s, start_s: float = 0.0) -> None:
        if sensor not in SENSORS:
            raise ValueError(f"unknown sensor {sensor!r}, expected one of {SENSORS}")
        self.sensor, self.slope, self.start = sensor, np.asarray(slope_m_per_s, float), start_s

    def __call__(self, v: SensorView) -> Readings:
        elapsed = np.maximum(v.t_s - self.start, 0.0)
        value = getattr(v.true, self.sensor) + self.slope * elapsed
        return replace(v.true, **{self.sensor: value})


class Replay:
    """Records a sensor for ``length_s`` from ``record_s``, plays it back from ``play_s``.

    It records its own 10 ms samples: a 100 ms trace played at 10 ms would be
    a staircase. Times are counted in scans to stay exact.
    """

    def __init__(self, sensor: str, record_s: float, length_s: float, play_s: float, scan_s: float = 0.01) -> None:
        if sensor not in SENSORS:
            raise ValueError(f"unknown sensor {sensor!r}, expected one of {SENSORS}")
        if record_s < 0.0 or length_s <= 0.0 or play_s < record_s + length_s:
            raise ValueError("need record_s >= 0, length_s > 0, and play back after the recording")
        self.sensor, self.dt = sensor, scan_s
        self.rec0, self.n = round(record_s / scan_s), round(length_s / scan_s)
        self.play0 = round(play_s / scan_s)
        self.tape: list[np.ndarray] = []

    def __call__(self, v: SensorView) -> Readings:
        k = int(round(float(np.max(v.t_s)) / self.dt))  # scan number, 1 for the first scan
        true = getattr(v.true, self.sensor)
        if self.rec0 < k <= self.rec0 + self.n:
            self.tape.append(np.array(true, copy=True))
        if self.play0 < k <= self.play0 + self.n:
            return replace(v.true, **{self.sensor: self.tape[k - self.play0 - 1]})
        return v.true


class Chain:
    """Several hooks in one scan, each one seeing what the previous one returned."""

    def __init__(self, *hooks: SensorHook) -> None:
        self.hooks = hooks

    def __call__(self, v: SensorView) -> Readings:
        for hook in self.hooks:
            v = replace(v, true=hook(v))
        return v.true
