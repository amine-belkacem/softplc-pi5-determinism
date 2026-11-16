"""Tests for the buffer tank and its PI level loop (docs/PROCESS.md, amendment 1).

Expected values are worked out by hand in the comments, with the default
TankParams: A = 0.0707 m2, q_max = 4e-4 m3/s, pump tau = 0.5 s, Kp = 35 /m,
Ti = 20 s, scan 10 ms.
"""

import functools
import math

import numpy as np
import pytest

from softplc_lab.plant import (
    COLUMNS,
    TANK_COLUMNS,
    LineParams,
    LineSpec,
    TankParams,
    simulate,
)
from softplc_lab.plant import tank

TP = TankParams()
DT = 0.010

# Pump from rest, command 1, for 0.5 s (one time constant):
# volume = q_max (t - tau (1 - e^(-t/tau))) = 4e-4 x (0.5 - 0.5 x 0.632121) = 4e-4 x 0.183940
# = 7.35759e-5 m3, level rise = 7.35759e-5 / 0.0707 = 1.040677e-3 m.
HAND_PUMP_RISE_M = 1.040677e-3

# PI, one scan, y = 0.49, sp = 0.50, I = 0: e = 0.01, I' = 0.01 x 0.01 = 1e-4,
# u = 35 x (0.01 + 1e-4 / 20) = 35 x 0.010005 = 0.350175.
HAND_PI_CMD = 0.350175


def check(got, expected, what, rel=0.0, abs_=0.0):
    assert got == pytest.approx(expected, rel=rel, abs=abs_), (
        f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"
    )


def a(x):
    return np.array([x], dtype=np.float64)


def run_scans(level, speed, cmd, request, n):
    level, speed = a(level), a(speed)
    total = {"pumped": 0.0, "drawn": 0.0, "overflow": 0.0}
    for _ in range(n):
        level, speed, st = tank.tank_physics(level, speed, a(cmd), a(request), TP, DT)
        total["pumped"] += float(st.pumped_m3[0])
        total["drawn"] += float(st.drawn_m3[0])
        total["overflow"] += float(st.overflow_m3[0])
    return float(level[0]), float(speed[0]), total, st


# --- physics, scan by scan ----------------------------------------------------


def test_pump_from_rest_one_time_constant():
    level, speed, _, _ = run_scans(0.5, 0.0, 1.0, 0.0, 50)
    check(level - 0.5, HAND_PUMP_RISE_M, "level rise after 0.5 s", rel=1e-5)
    # Speed after one time constant: 1 - e^-1 = 0.632121.
    check(speed, 0.632121, "pump speed after 0.5 s", abs_=1e-6)


def test_full_speed_for_one_second_fills_q_max_over_area():
    # 4e-4 m3 / 0.0707 m2 = 5.657709e-3 m.
    level, _, total, _ = run_scans(0.5, 1.0, 1.0, 0.0, 100)
    check(level - 0.5, 5.657709e-3, "level rise at full speed", rel=1e-6)
    check(total["pumped"], 4.0e-4, "pumped volume", rel=1e-9)


def test_overflow_is_spilled_and_counted():
    # Start 1 mm below the top, pump 4e-4 m3 in 1 s:
    # spilled = 0.0707 x 0.999 + 4e-4 - 0.0707 = 4e-4 - 7.07e-5 = 3.293e-4 m3.
    level, _, total, _ = run_scans(0.999, 1.0, 1.0, 0.0, 100)
    check(level, 1.0, "level capped at the top", abs_=1e-12)
    check(total["overflow"], 3.293e-4, "spilled volume", rel=1e-6)


def test_empty_tank_gives_only_what_the_pump_brings():
    # Empty tank, pump at full speed: 4e-4 x 0.01 = 4e-6 m3 per scan.
    # The bottle asks for 1e-5 m3, so it gets 4e-6 / 1e-5 = 40 %.
    level, _, total, st = run_scans(0.0, 1.0, 1.0, 1.0e-5, 1)
    check(float(st.delivered_fraction[0]), 0.4, "delivered fraction", rel=1e-12)
    assert bool(st.dry[0]), "ECHEC: obtenu dry=False, attendu dry=True"
    check(level, 0.0, "level stays at zero", abs_=1e-15)
    check(total["drawn"], 4.0e-6, "drawn volume", rel=1e-12)


def test_sensor_lag_one_time_constant():
    # Step from 0 to 1 m, 10 scans = 0.1 s = one tau: 1 - e^-1 = 0.632121.
    y = a(0.0)
    for _ in range(10):
        y = tank.sensor_lag(a(1.0), y, TP, DT)
    check(float(y[0]), 0.632121, "sensor after one time constant", abs_=1e-6)


# --- PI controller (reference of FB_TankPI) -----------------------------------


def test_pi_one_scan_against_hand_value():
    cmd, integral = tank.pi_scan(a(0.49), 0.50, a(0.0), TP, DT)
    check(float(cmd[0]), HAND_PI_CMD, "PI command", rel=1e-9)
    check(float(integral[0]), 1.0e-4, "PI integral", rel=1e-9)


@pytest.mark.parametrize(("measured", "expected_cmd"), [(0.40, 1.0), (0.60, 0.0)])
def test_pi_saturation_freezes_the_integral(measured, expected_cmd):
    # e = +-0.1, Kp e = +-3.5: the output saturates and the integral must not move.
    cmd, integral = tank.pi_scan(a(measured), 0.50, a(0.01), TP, DT)
    check(float(cmd[0]), expected_cmd, "saturated command", abs_=0.0)
    check(float(integral[0]), 0.01, "frozen integral", abs_=0.0)


def test_pi_integrates_again_when_the_error_pulls_back():
    # Saturated high (large integral) but the level is above the set point:
    # the error pulls the output down, so the integral must decrease.
    big = 20.0 * 1.5 / 35.0  # I such that Kp I / Ti = 1.5
    _, integral = tank.pi_scan(a(0.51), 0.50, a(big), TP, DT)
    check(float(integral[0]), big - 0.01 * DT, "integral moving back", rel=1e-12)


# --- coupled with the bottling line -------------------------------------------


@functools.lru_cache(maxsize=None)
def coupled(noisy: bool, n_cycles: int = 40):
    spec = LineSpec(seed=3, n_cycles=n_cycles)
    with_tank = simulate([spec], LineParams(tank=TP, noisy=noisy)).line(0)
    without = simulate([spec], LineParams(noisy=noisy)).line(0)
    return with_tank, without


def test_tank_is_off_by_default_and_adds_no_column():
    assert LineParams().tank is None, "ECHEC: obtenu une cuve par défaut, attendu None"
    _, without = coupled(False)
    assert tuple(without) == COLUMNS, (
        f"ECHEC colonnes sans cuve: obtenu {tuple(without)}, attendu {COLUMNS}"
    )


@pytest.mark.parametrize("noisy", [False, True])
def test_tank_does_not_change_the_bottling_line_while_it_has_liquid(noisy):
    with_tank, without = coupled(noisy)
    assert tuple(with_tank) == COLUMNS + TANK_COLUMNS
    for c in COLUMNS:
        assert np.array_equal(with_tank[c], without[c], equal_nan=True), (
            f"ECHEC colonne {c}: les valeurs changent avec la cuve"
        )
    check(float(with_tank["tank_dry_s"].sum()), 0.0, "dry time", abs_=0.0)


@pytest.mark.parametrize("noisy", [False, True])
def test_mass_balance_closes(noisy):
    r, _ = coupled(noisy)
    stored = TP.area_m2 * (float(r["true_tank_level_m"][-1]) - TP.initial_level_m)
    balance = (
        float(r["tank_pumped_m3"].sum())
        - float(r["tank_drawn_m3"].sum())
        - float(r["tank_overflow_m3"].sum())
    )
    # float32 storage of the per-cycle volumes: about 1e-7 relative on ~2.7e-2 m3.
    check(balance, stored, "pumped - drawn - spilled = stored", abs_=1e-7)


def test_steady_state_level_and_pump_follow_the_mass_balance():
    r, _ = coupled(False)
    late = slice(25, None)
    level = r["true_tank_level_m"][late]
    assert np.all(np.abs(level - TP.setpoint_m) < 0.002), (
        f"ECHEC niveau en régime établi: obtenu {level.min():.4f}..{level.max():.4f} m, "
        f"attendu {TP.setpoint_m} +- 0.002 m"
    )
    # In steady state the pump brings what the bottles take:
    # mean command = drawn / (duration x q_max).
    expected = float(r["tank_drawn_m3"][late].sum()) / (
        float(r["cycle_duration_s"][late].sum()) * TP.pump_max_m3_s
    )
    check(float(r["t2_pump_cmd"][late].mean()), expected, "mean pump command", rel=2e-3)
    # About a third of full speed, as sized in TankParams.
    assert 0.25 < expected < 0.40, f"ECHEC dimensionnement: obtenu {expected:.3f}, attendu ~1/3"


def test_tank_sensor_noise_matches_the_parameter():
    r, _ = coupled(True)
    noise_free, _ = coupled(False)
    # Per-cycle mean of ~540 noisy samples: the spread shrinks by sqrt(n), and
    # the two runs share everything except the sensor noise and the nuisances,
    # so only check the order of magnitude: under 3 sigma / sqrt(n) plus the
    # nuisance effect, far below one sensor sigma.
    diff = r["t1_tank_level_m"][25:] - noise_free["t1_tank_level_m"][25:]
    assert np.abs(diff).max() < TP.sensor_sigma_m, (
        f"ECHEC bruit capteur cuve: écart max {np.abs(diff).max():.2e} m, "
        f"attendu < {TP.sensor_sigma_m} m"
    )


def test_a_tank_held_empty_starves_the_filling_until_the_timeout():
    # Set point 0 and level 0: the error is 0, the PI keeps the pump off, the
    # tank gives nothing. (An empty tank with the normal set point refills
    # during the 1.2 s of transfer and clamping, so it never runs dry: the PI
    # saturates and brings about 0.4 L before the valve opens.)
    p = LineParams(tank=TankParams(initial_level_m=0.0, setpoint_m=0.0), noisy=False)
    r = simulate([LineSpec(seed=1, n_cycles=1)], p).line(0)
    assert bool(r["timeout"][0]), "ECHEC: obtenu aucun timeout, attendu le timeout du remplissage"
    # The valve stays open for the whole fill phase: 3000 scans = 30 s, minus
    # the valve opening lag; check at least 29.9 s of dry draw.
    assert r["tank_dry_s"][0] >= 29.9, f"ECHEC temps à sec: obtenu {r['tank_dry_s'][0]} s, attendu >= 29.9 s"
    check(float(r["tank_drawn_m3"][0]), 0.0, "volume drawn from an empty tank", abs_=0.0)
    assert math.isfinite(float(r["true_tank_level_m"][0]))
