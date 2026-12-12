"""Counter-based random numbers for the plant.

Every random value of the plant is a pure function of
(run seed, process cycle, step inside the cycle, stream id). I chose this
over one numpy Generator per batch for a practical reason: a line must give
exactly the same data whether it is simulated alone (the real-time driver,
one line) or inside a batch of a thousand lines (the accelerated generator).
With a shared Generator, the draws of one line would depend on how many
other lines sit next to it.

The mixing function is splitmix64 (Steele, Lea and Flood, 2014), applied in
a chain over the four keys. Normals come from Box-Muller on two independent
uniforms. All arithmetic is uint64 and wraps modulo 2^64 on purpose.
"""

from __future__ import annotations

import numpy as np

_GOLDEN = np.uint64(0x9E3779B97F4A7C15)
_MUL1 = np.uint64(0xBF58476D1CE4E5B9)
_MUL2 = np.uint64(0x94D049BB133111EB)
_S30 = np.uint64(30)
_S27 = np.uint64(27)
_S31 = np.uint64(31)
_S11 = np.uint64(11)
_TWO_POW_M53 = 1.0 / 9007199254740992.0  # 2^-53


class Stream:
    """Stream ids. Each one is an independent source of randomness."""

    Y1_NOISE = 1  # filling-station level sensor, every scan
    Y2_NOISE = 2  # check-station level sensor, every scan
    SLIP_IN = 3  # conveyor slip, segment to the filling station
    SLIP_OUT = 4  # conveyor slip, segment to the check station
    COULOMB = 5  # cylinder dry friction of the cycle
    DEAD_TIME = 6  # solenoid valve dead time of the cycle
    PRESSURE = 7  # supply pressure innovation
    RECIPE = 8  # recipe change event
    STOP = 9  # line stop / restart event
    TANK_NOISE = 10  # buffer tank level sensor, every scan
    FOAM_EVENT = 11  # foam on this bottle or not
    FOAM_HEIGHT = 12  # how high the foam is
    WATERMARK = 13  # pump watermark signal (F17), every scan


def _mix(z: np.ndarray) -> np.ndarray:
    z = z + _GOLDEN
    z = (z ^ (z >> _S30)) * _MUL1
    z = (z ^ (z >> _S27)) * _MUL2
    return z ^ (z >> _S31)


def _as_u64(values) -> np.ndarray:
    arr = np.asarray(values)
    if arr.dtype.kind == "i" and np.any(arr < 0):
        raise ValueError("counter keys must be >= 0")
    return arr.astype(np.uint64)


def _hash(seed, cycle, step, stream: int) -> np.ndarray:
    # numpy warns on wrap-around for 0-d values only; the wrap is the point.
    with np.errstate(over="ignore"):
        z = _mix(_as_u64(seed) ^ np.uint64(stream))
        z = _mix(z ^ _as_u64(cycle))
        return _mix(z ^ _as_u64(step))


def uniform(seed, cycle, step, stream: int) -> np.ndarray:
    """Uniform in [0, 1) with 53 random bits. Broadcasts over its keys."""
    return (_hash(seed, cycle, step, 2 * stream) >> _S11).astype(np.float64) * _TWO_POW_M53


def normal(seed, cycle, step, stream: int) -> np.ndarray:
    """Standard normal by Box-Muller. Broadcasts over its keys."""
    # u1 in (0, 1] so that log(u1) is finite.
    u1 = ((_hash(seed, cycle, step, 2 * stream) >> _S11).astype(np.float64) + 1.0) * _TWO_POW_M53
    u2 = (_hash(seed, cycle, step, 2 * stream + 1) >> _S11).astype(np.float64) * _TWO_POW_M53
    return np.sqrt(-2.0 * np.log(u1)) * np.cos(2.0 * np.pi * u2)
