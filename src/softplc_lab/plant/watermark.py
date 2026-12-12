"""Signal added to the pump command, for physical watermarking (F17).

A watermark is a small known signal the controller adds to an actuator. If the
sensors are replayed or forged, their answer to that signal goes missing, and a
detector that knows the signal can see it. This module only provides the input:
choosing the signal and detecting with it is the job of the attack project.

The signal is added after the whole PI block, then the sum is clamped to
[0, 1]. The PI and its anti-windup never see it, so ``tank.pi_scan`` and the ST
block FB_TankPI stay as they are.

A signal is any callable ``signal(t_s) -> values``. ``t_s`` holds the time of
the scan, one value per line (the same clock as the F15 hook). The result is
one value per line, or a scalar for every line. It is called once per scan, in
scan order, so it may keep a state of its own.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence

import numpy as np

from . import rng

PumpSignal = Callable[[np.ndarray], "np.ndarray | float"]


def evaluate(signal: PumpSignal, t_s: np.ndarray) -> np.ndarray:
    """Call the signal and check it gives one finite value per line."""
    n = t_s.shape[0]
    values = np.broadcast_to(np.asarray(signal(t_s), dtype=np.float64), (n,))
    if not np.all(np.isfinite(values)):
        raise ValueError("the pump signal must be finite")
    return values.copy()


def apply(pi_cmd: np.ndarray, values: np.ndarray) -> np.ndarray:
    """Pump command actually sent: PI output plus signal, clamped to [0, 1]."""
    return np.clip(pi_cmd + values, 0.0, 1.0)


def _scan_index(t_s: np.ndarray, scan_s: float) -> np.ndarray:
    # The clock is steps * scan_s: round back to the whole scan number.
    return np.rint(np.asarray(t_s, dtype=np.float64) / scan_s).astype(np.int64)


class Zero:
    """Signal present but zero. Must change nothing at all (F17 check)."""

    def __call__(self, t_s: np.ndarray) -> np.ndarray:
        return np.zeros_like(np.asarray(t_s, dtype=np.float64))


class Table:
    """A known sequence, one value per scan from the first scan on, then 0.

    ``values`` has one row per scan, and optionally one column per line.
    Value k is used at scan k + 1, i.e. at t = (k + 1) * scan_s.
    """

    def __init__(self, values: Sequence[float] | np.ndarray, scan_s: float = 0.01) -> None:
        self.values = np.asarray(values, dtype=np.float64)
        if self.values.ndim not in (1, 2) or self.values.shape[0] == 0:
            raise ValueError("values must be a non-empty 1-D or 2-D array")
        self.scan_s = scan_s

    def __call__(self, t_s: np.ndarray) -> np.ndarray:
        k = _scan_index(t_s, self.scan_s) - 1
        inside = (k >= 0) & (k < self.values.shape[0])
        kk = np.clip(k, 0, self.values.shape[0] - 1)
        if self.values.ndim == 1:
            v = self.values[kk]
        else:
            v = self.values[kk, np.arange(kk.shape[0])]
        return np.where(inside, v, 0.0)


class Gaussian:
    """White Gaussian signal, a new draw every scan, reproducible from its seed.

    ``sigma`` and ``seed`` may be one value per line. The draws come from the
    counter-based generator of ``rng`` on a stream of their own, so turning the
    signal on does not move any other random draw of the plant.
    """

    def __init__(self, sigma, seed=0, start_s: float = 0.0, scan_s: float = 0.01) -> None:
        self.sigma = np.asarray(sigma, dtype=np.float64)
        if np.any(self.sigma < 0):
            raise ValueError("sigma must be >= 0")
        self.seed = np.asarray(seed, dtype=np.uint64)
        self.start_s = start_s
        self.scan_s = scan_s

    def __call__(self, t_s: np.ndarray) -> np.ndarray:
        k = _scan_index(t_s, self.scan_s)
        z = rng.normal(self.seed, 0, k, rng.Stream.WATERMARK)
        on = k >= round(self.start_s / self.scan_s)
        return np.where(on, self.sigma * z, 0.0)
