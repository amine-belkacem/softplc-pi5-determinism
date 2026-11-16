"""Buffer tank upstream of the filling valve, and the PLC level loop that keeps it full.

Why this part exists: the bottling sequence is all on/off (belt, cylinder,
valve). A continuous loop gives the projects that reuse this plant something
the sequence cannot: a measured value that a controller acts on every scan.
plc-drift-twin can watch the pump wear, and the stealthy-attack bench can
forge the level reading or watermark the pump command.

The physics, per line:

    A dh/dt = q_pump - q_draw

with q_pump = q_max * s, s the pump speed (first-order response to the PLC
command), and q_draw the liquid that goes into the bottle. A pressure
regulator sits between the tank and the nozzle, so the tank level does not
change the filling rate as long as there is liquid. An empty tank starves the
filling; a full tank overflows and the spilled volume is counted. Those two
are the damage an attack on the level loop can do.

All functions work on numpy arrays, one entry per line. The PI controller
is the Python reference of the Structured Text block FB_TankPI, which will be
written with the rest of the process program.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .params import TankParams


@dataclass
class TankStep:
    """What one scan of tank physics produced, per line."""

    delivered_fraction: np.ndarray  # share of the requested draw the tank could give
    pumped_m3: np.ndarray
    drawn_m3: np.ndarray
    overflow_m3: np.ndarray
    dry: np.ndarray  # True when the tank could not give the whole draw


def pump_volume(speed: np.ndarray, cmd: np.ndarray, p: TankParams, dt: float):
    """Exact zero-order-hold step of the pump: (new speed, volume pumped over dt).

    s(t) = c + (s0 - c) e^(-t/tau), and the volume is q_max times its integral.
    """
    a = math.exp(-dt / p.pump_tau_s)
    integral = cmd * dt + (speed - cmd) * p.pump_tau_s * (1.0 - a)
    return cmd + (speed - cmd) * a, p.pump_max_m3_s * integral


def tank_physics(
    level: np.ndarray,
    speed: np.ndarray,
    cmd: np.ndarray,
    draw_request_m3: np.ndarray,
    p: TankParams,
    dt: float,
) -> tuple[np.ndarray, np.ndarray, TankStep]:
    """Advance the tank by one scan. Returns (new level, new pump speed, step record).

    The pumped volume and the draw of one scan are applied together. With a
    10 ms scan the level moves by well under a millimetre per scan, so the
    order inside the scan does not matter for anything measured here.
    """
    new_speed, pumped = pump_volume(speed, cmd, p, dt)
    available = p.area_m2 * level + pumped
    drawn = np.minimum(draw_request_m3, available)
    with np.errstate(divide="ignore", invalid="ignore"):
        fraction = np.where(draw_request_m3 > 0.0, drawn / draw_request_m3, 1.0)
    volume = available - drawn
    capacity = p.area_m2 * p.height_m
    overflow = np.maximum(volume - capacity, 0.0)
    volume = volume - overflow
    step = TankStep(
        delivered_fraction=fraction,
        pumped_m3=pumped,
        drawn_m3=drawn,
        overflow_m3=overflow,
        dry=drawn < draw_request_m3,
    )
    return volume / p.area_m2, new_speed, step


def sensor_lag(level: np.ndarray, filtered: np.ndarray, p: TankParams, dt: float) -> np.ndarray:
    """First-order lag of the tank level sensor, exact over one scan."""
    return level + (filtered - level) * math.exp(-dt / p.sensor_tau_s)


def pi_scan(
    measured: np.ndarray,
    setpoint: float | np.ndarray,
    integral: np.ndarray,
    p: TankParams,
    dt: float,
) -> tuple[np.ndarray, np.ndarray]:
    """One scan of the level PI. Returns (pump command in [0, 1], new integral).

    u = Kp (e + I / Ti), with I the integral of the error e = sp - y.
    Anti-windup by conditional integration: the integral is frozen when the
    output is saturated and the error would push it further out. This is the
    simplest scheme to write in ST and to check by hand.
    """
    error = setpoint - measured
    candidate = integral + error * dt
    unclamped = p.kp_per_m * (error + candidate / p.ti_s)
    pushing_out = ((unclamped > 1.0) & (error > 0.0)) | ((unclamped < 0.0) & (error < 0.0))
    new_integral = np.where(pushing_out, integral, candidate)
    cmd = np.clip(p.kp_per_m * (error + new_integral / p.ti_s), 0.0, 1.0)
    return cmd, new_integral
