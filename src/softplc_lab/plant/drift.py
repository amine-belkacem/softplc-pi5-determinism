"""Progressive drifts injected into the plant, and the per-line run spec.

A drift moves one physical parameter from its nominal value (at ``onset``)
to its failure value (at ``onset + life``), following a shape function
f(x) with x = (cycle - onset) / life:

* linear:      f(x) = x
* exponential: f(x) = (exp(k x) - 1) / (exp(k) - 1), k = 3 (wear that speeds up)
* step:        f(x) = 1 for every cycle >= onset (abrupt fault, used by tests
               and by the failure calibration)

f(0) = 0 and f(1) = 1 in all three cases, so the failure cycle is exactly
``onset + life`` by construction. After the failure the drift keeps going
(x > 1), which is what a real part would do.

``severity`` is the parameter value at failure:

* cylinder wear: multiplier on viscous friction (dry friction follows at half
  the rate);
* conveyor friction: multiplier on the load torque;
* valve flow loss: multiplier on the flow coefficient (below 1);
* sensor fouling: offset of the filling-station sensor in metres, the
  sensor noise grows with it.

The default severities come from ``failure.failure_severity``, which
calibrates them on the noise-free plant against the failure thresholds of
the specification.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

EXP_SHAPE_RATE = 3.0


class DriftKind(IntEnum):
    NONE = 0
    CYLINDER_WEAR = 1
    CONVEYOR_FRICTION = 2
    VALVE_FLOW = 3
    SENSOR_FOULING = 4


class DriftShape(IntEnum):
    LINEAR = 0
    EXPONENTIAL = 1
    STEP = 2


@dataclass(frozen=True)
class LineSpec:
    """Everything needed to replay one line, cycle for cycle."""

    seed: int
    n_cycles: int
    kind: DriftKind = DriftKind.NONE
    onset: int = 0
    life: int = 1
    shape: DriftShape = DriftShape.LINEAR
    severity: float = math.nan

    def __post_init__(self) -> None:
        if not 0 <= self.seed < 2**63:
            raise ValueError(f"seed must be in [0, 2^63), got {self.seed}")
        if self.n_cycles < 0:
            raise ValueError(f"n_cycles must be >= 0, got {self.n_cycles}")
        if self.kind is DriftKind.NONE:
            return
        if self.onset < 0:
            raise ValueError(f"onset must be >= 0, got {self.onset}")
        if self.life < 1:
            raise ValueError(f"life must be >= 1 cycle, got {self.life}")
        if not math.isfinite(self.severity):
            raise ValueError(f"a {self.kind.name} drift needs a finite severity")
        if self.kind is DriftKind.VALVE_FLOW and not 0.0 < self.severity < 1.0:
            raise ValueError(f"valve severity must be in (0, 1), got {self.severity}")
        if self.kind in (DriftKind.CYLINDER_WEAR, DriftKind.CONVEYOR_FRICTION) and (
            self.severity <= 1.0
        ):
            raise ValueError(f"{self.kind.name} severity must be > 1, got {self.severity}")
        if self.kind is DriftKind.SENSOR_FOULING and self.severity <= 0.0:
            raise ValueError(f"sensor fouling severity must be > 0, got {self.severity}")

    @property
    def failure_cycle(self) -> int | None:
        return None if self.kind is DriftKind.NONE else self.onset + self.life


def health_fraction(cycle, onset, life, shape) -> np.ndarray:
    """Shape function f, 0 before onset. Broadcasts over its arguments."""
    cycle = np.asarray(cycle, dtype=np.float64)
    onset = np.asarray(onset, dtype=np.float64)
    life = np.asarray(life, dtype=np.float64)
    shape = np.asarray(shape)

    x = (cycle - onset) / life
    started = x >= 0.0
    x = np.maximum(x, 0.0)
    exp_f = np.expm1(EXP_SHAPE_RATE * x) / math.expm1(EXP_SHAPE_RATE)
    f = np.where(
        shape == DriftShape.EXPONENTIAL,
        exp_f,
        np.where(shape == DriftShape.STEP, 1.0, x),
    )
    return np.where(started, f, 0.0)
