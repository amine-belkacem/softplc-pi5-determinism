"""Tests for the sorting station (docs/PROCESS.md).

Hand values use the default parameters: 0.125 m/s filling rate, 20 ms valve
lag, 30 ms sensor lag, 4 mm tolerance, set point 0.20 m.
"""

import dataclasses

import numpy as np
import pytest

from softplc_lab.plant import (
    COLUMNS,
    SORTING_COLUMNS,
    LineParams,
    LineSpec,
    SortingParams,
    TankParams,
    simulate,
)
from softplc_lab.plant import cylinder
from softplc_lab.plant.params import CylinderParams

# A good bottle: 0.20 + 0.125 x (0.020 + 0.030) = 0.20625 m.
HAND_GOOD_LEVEL_M = 0.206250

# Cylinder, one 10 ms scan from rest, 5 bar, no cushion:
# v = (3.14e-4 x 5e5 - 20) / 900 = 0.1522222 m/s, k = 900 / 1.5 = 600 /s,
# a = e^-6 = 0.00247875, x = v (0.01 - (1 - a) / 600)
#   = 0.1522222 x (0.01 - 0.001662535) = 0.001269147 m.
HAND_ONE_SCAN_M = 0.001269147


def check(got, expected, what, abs_=0.0):
    assert got == pytest.approx(expected, abs=abs_), (
        f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"
    )


def params(noisy=False, **sorting):
    return LineParams(sorting=SortingParams(**sorting), noisy=noisy)


def bottle(p, n=2):
    """Second bottle of a line: the conveyor is in its regular regime."""
    line = simulate([LineSpec(seed=1000, n_cycles=n)], p).line(0)
    return {k: float(v[n - 1]) for k, v in line.items()}


def test_cylinder_one_scan_from_rest():
    one = np.ones(1)
    p = CylinderParams(cushion_factor=1.0)
    x, v = cylinder.advance(0 * one, 0 * one, one > 0, 0.01 * one, 5e5 * one, 20 * one, one, p)
    check(float(x[0]), HAND_ONE_SCAN_M, "course apres 10 ms", abs_=1e-8)
    check(float(v[0]), 0.1522222 * (1 - 0.00247875), "vitesse apres 10 ms", abs_=1e-6)


def test_station_is_off_by_default_and_adds_no_column():
    result = simulate([LineSpec(seed=1000, n_cycles=1)])
    assert tuple(result.columns) == COLUMNS
    with_station = simulate([LineSpec(seed=1000, n_cycles=1)], params())
    assert tuple(with_station.columns) == COLUMNS + SORTING_COLUMNS


def test_first_bottle_is_identical_up_to_the_check_station():
    specs = [LineSpec(seed=1000 + i, n_cycles=1) for i in range(20)]
    without = simulate(specs, LineParams())
    with_station = simulate(specs, params(noisy=True))
    for name in COLUMNS:
        if name != "cycle_duration_s":  # the station makes the cycle longer
            # NaN where the noise closed the valve before the true crossing
            same = np.array_equal(without.columns[name], with_station.columns[name], equal_nan=True)
            assert same, f"ECHEC {name} modifie par le poste de tri"


def test_later_bottles_keep_their_noise_free_durations():
    # Not bit-identical: the belt starts the next bottle with another residual
    # speed, which can move the arrival (f1) by a scan and shift the noise.
    without, with_station = bottle(LineParams(noisy=False), n=5), bottle(params(), n=5)
    for name in ("f2_stroke_s", "f3_fill_s", "true_stroke_s", "true_fill_s"):
        check(with_station[name], without[name], name, abs_=1e-6)


def test_good_bottle_is_accepted():
    b = bottle(params())
    check(b["true_level_m"], HAND_GOOD_LEVEL_M, "niveau final", abs_=1e-6)
    check((b["true_bad"], b["s2_rejected"], b["true_in_bin"]), (0, 0, 0), "bonne bouteille")


def test_foam_leaves_a_bottle_short_and_it_is_rejected():
    # 10 mm of foam: the valve closes 10 mm early, 0.20625 - 0.010 = 0.19625 m.
    b = bottle(params(foam_prob=1.0, foam_min_m=0.010, foam_max_m=0.010))
    check(b["true_level_m"], 0.19625, "niveau avec mousse", abs_=1e-6)
    check((b["true_bad"], b["s2_rejected"], b["true_in_bin"]), (1, 1, 1), "bouteille courte")
    check(b["foam_m"], 0.010, "mousse enregistree", abs_=1e-7)
    check(b["sensor_offset_m"], 0.0, "derive capteur non melangee a la mousse")


def test_comparing_with_the_bare_set_point_would_reject_good_bottles():
    # 6.25 mm of in-flight liquid is more than the 4 mm tolerance.
    b = bottle(params(in_flight_m=0.0))
    check(b["s2_rejected"], 1, "rejet a tort sans correction")


def test_campaign_of_1000_bottles_has_no_sorting_error():
    # Python reference of requirement F3; the PLC version comes at J2.
    specs = [LineSpec(seed=1000 + i, n_cycles=50) for i in range(20)]
    c = simulate(specs, params(noisy=True, foam_prob=0.05)).columns
    foam, bad = c["foam_m"] > 0, c["true_bad"] == 1
    rejected, in_bin = c["s2_rejected"] == 1, c["true_in_bin"] == 1
    check(int(bad.size), 1000, "nombre de bouteilles")
    # Binomial(1000, 0.05): mean 50, sigma 6.9, so 22 to 78 is 4 sigma.
    assert 22 <= foam.sum() <= 78, f"ECHEC bouteilles avec mousse: obtenu={foam.sum()}"
    check(int((rejected & ~bad).sum()), 0, "bonnes bouteilles rejetees")
    check(int((~rejected & bad).sum()), 0, "mauvaises bouteilles acceptees")
    assert np.array_equal(bad, foam), "ECHEC seules les bouteilles avec mousse sont mauvaises"
    assert np.array_equal(rejected, in_bin), "ECHEC decision et chute dans le bac different"


def test_stuck_reject_cylinder_times_out_and_the_bottle_stays_on_the_belt():
    # 1000 N of dry friction against 157 N of push: the rod cannot move.
    stuck = CylinderParams(stroke_m=0.100, switch_extended_m=0.099, coulomb_n=1000.0)
    b = bottle(params(cylinder=stuck, foam_prob=1.0), n=1)
    check((b["s2_rejected"], b["true_in_bin"], b["timeout"]), (1, 0, 1), "verin bloque")


def test_station_works_with_the_tank():
    # 2 bottles of 0.20625 m x 3.3e-3 m2 = 1.36125e-3 m3 drawn from the tank.
    p = dataclasses.replace(params(), tank=TankParams())
    line = simulate([LineSpec(seed=1000, n_cycles=2)], p).line(0)
    check(float(line["tank_drawn_m3"].sum()), 1.36125e-3, "volume tire", abs_=1e-8)


@pytest.mark.parametrize(
    "kwargs",
    [{"foam_prob": 1.5}, {"foam_min_m": 0.05, "foam_max_m": 0.01}, {"push_off_m": 0.2}],
)
def test_invalid_parameters_are_refused(kwargs):
    with pytest.raises(ValueError):
        SortingParams(**kwargs)
