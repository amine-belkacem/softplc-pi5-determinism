"""Failure thresholds of the specification, turned into drift severities.

The specification defines a failure on what the operator would notice:

* cylinder wear: stroke time above 1.5 x nominal;
* conveyor friction: transfer time above 1.4 x nominal;
* valve flow loss: filling time above 1.5 x nominal;
* sensor fouling: filling-sensor offset above 4 mm (the recipe tolerance).

For the first three, the parameter value that produces the threshold is not
obvious (dead time, dry friction, cushioning and lags all get in the way),
so I find it on the noise-free plant: a grid of severities simulated in one
batch, then a linear interpolation where the continuous ("true") duration
crosses the threshold. The second cycle is used, once the conveyor is in its
regular regime.
"""

from __future__ import annotations

from functools import lru_cache

import numpy as np

from .drift import DriftKind, DriftShape, LineSpec
from .line import simulate
from .params import LineParams

FAILURE_RATIO = {
    DriftKind.CYLINDER_WEAR: 1.5,
    DriftKind.CONVEYOR_FRICTION: 1.4,
    DriftKind.VALVE_FLOW: 1.5,
}
FAILURE_SENSOR_OFFSET_M = 0.004

_TRUE_COLUMN = {
    DriftKind.CYLINDER_WEAR: "true_stroke_s",
    DriftKind.CONVEYOR_FRICTION: "true_transfer_s",
    DriftKind.VALVE_FLOW: "true_fill_s",
}
_GRID = {
    DriftKind.CYLINDER_WEAR: (1.001, 4.0),
    DriftKind.CONVEYOR_FRICTION: (1.001, 4.5),
    DriftKind.VALVE_FLOW: (0.999, 0.3),
}
_GRID_POINTS = 701
_REFERENCE_CYCLE = 1


def degradation_ratio(kind: DriftKind, severities, params: LineParams | None = None):
    """Noise-free duration ratio (drifted / nominal) for each severity."""
    params = (params or LineParams()).noise_free()
    column = _TRUE_COLUMN[kind]
    n_cycles = _REFERENCE_CYCLE + 1
    nominal = simulate([LineSpec(seed=0, n_cycles=n_cycles)], params).line(0)[column]
    specs = [
        LineSpec(
            seed=0,
            n_cycles=n_cycles,
            kind=kind,
            onset=0,
            life=1,
            shape=DriftShape.STEP,
            severity=float(s),
        )
        for s in severities
    ]
    drifted = simulate(specs, params).columns[column][:, _REFERENCE_CYCLE]
    return drifted.astype(np.float64) / float(nominal[_REFERENCE_CYCLE])


@lru_cache(maxsize=None)
def failure_severity(kind: DriftKind, params: LineParams | None = None) -> float:
    """Severity at which the drift reaches the failure threshold."""
    if kind is DriftKind.SENSOR_FOULING:
        return FAILURE_SENSOR_OFFSET_M
    if kind not in FAILURE_RATIO:
        raise ValueError(f"no failure threshold for {kind!r}")

    lo, hi = _GRID[kind]
    grid = np.linspace(lo, hi, _GRID_POINTS)
    ratio = degradation_ratio(kind, grid, params)
    target = FAILURE_RATIO[kind]
    above = np.nonzero(ratio >= target)[0]
    if above.size == 0 or above[0] == 0:
        raise RuntimeError(
            f"{kind.name}: threshold {target} not bracketed by the grid "
            f"(ratio from {ratio[0]:.3f} to {ratio[-1]:.3f})"
        )
    i = above[0]
    r0, r1 = ratio[i - 1], ratio[i]
    return float(grid[i - 1] + (target - r0) / (r1 - r0) * (grid[i] - grid[i - 1]))
