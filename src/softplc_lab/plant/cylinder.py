"""Pneumatic cylinder over one scan, exact zero-order-hold solution.

Shared by the clamp cylinder and the reject cylinder. The time constant
m / b is about 2 ms, shorter than the 10 ms scan: Euler would diverge.
"""

from __future__ import annotations

import numpy as np

from .params import CylinderParams


def advance(
    x: np.ndarray,
    v: np.ndarray,
    extend: np.ndarray,
    active_s: np.ndarray,
    pressure_pa: np.ndarray,
    dry_n: np.ndarray,
    viscous_mult: np.ndarray,
    p: CylinderParams,
) -> tuple[np.ndarray, np.ndarray]:
    """One scan of motion towards the commanded end. Returns (position, speed).

    ``active_s`` is the part of the scan left after the solenoid dead time.
    """
    direction = np.where(extend, 1.0, -1.0)
    area = p.piston_area_m2 * np.where(extend, 1.0, p.rod_side_ratio)
    force = np.maximum(area * pressure_pa - dry_n, 0.0)
    in_cushion = np.where(extend, x >= p.stroke_m - p.cushion_m, x <= p.cushion_m)
    damping = p.viscous_n_s_m * viscous_mult * np.where(in_cushion, p.cushion_factor, 1.0)
    v_ss = direction * force / damping
    k = damping / p.mass_kg
    a = np.exp(-active_s * k)
    x_new = x + (v_ss * active_s + (v - v_ss) * (1.0 - a) / k)
    v_new = v_ss + (v - v_ss) * a
    at_end = (x_new >= p.stroke_m) | (x_new <= 0.0)
    return np.clip(x_new, 0.0, p.stroke_m), np.where(at_end, 0.0, v_new)
