"""Tests for the vectorised bottling line.

The noise-free durations are worked out by hand in the comments.
"""

import dataclasses
import functools
import math
import time

import numpy as np
import pytest

from softplc_lab.plant import (
    DriftKind,
    DriftShape,
    LineParams,
    LineSpec,
    failure_severity,
    health_fraction,
    simulate,
)
from softplc_lab.plant.failure import FAILURE_RATIO, degradation_ratio
from softplc_lab.plant.params import CylinderParams

NOISE_FREE = LineParams().noise_free()

# Transfer in, cycle 0, belt starting from rest: v(t) = v (1 - e^(-t/tau)),
# v = 0.5 x (1 - 0.2) = 0.4 m/s, tau = 0.15 s, so x(t) = v (t - tau (1 - e^(-t/tau))).
# x = 0.40 m gives t - 0.15 (1 - e^(-t/0.15)) = 1, t = 1.15 - 0.15 e^(-7.667) = 1.149930 s.
HAND_TRANSFER_S = 1.149930


def check(got, expected, what, rel=0.0, abs_=0.0):
    assert got == pytest.approx(expected, rel=rel, abs=abs_), (
        f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"
    )


def one_line(spec=None, params=NOISE_FREE):
    spec = spec or LineSpec(seed=1, n_cycles=2)
    return simulate([spec], params).line(0)


# --- drift shape --------------------------------------------------------------


def test_health_fraction_shapes():
    # Onset 100, life 200, cycle 200 is mid-life (x = 0.5).
    # Exponential: (e^1.5 - 1) / (e^3 - 1) = 3.481689 / 19.085537 = 0.182426.
    lin = health_fraction(200, 100, 200, DriftShape.LINEAR)
    exp = health_fraction(200, 100, 200, DriftShape.EXPONENTIAL)
    step = health_fraction(100, 100, 200, DriftShape.STEP)
    check(float(lin), 0.5, "linear mid-life", abs_=1e-12)
    check(float(exp), 0.182426, "exponential mid-life", abs_=1e-6)
    check(float(step), 1.0, "step at onset", abs_=0.0)


@pytest.mark.parametrize("shape", list(DriftShape))
def test_health_fraction_is_zero_before_onset_and_one_at_failure(shape):
    check(float(health_fraction(99, 100, 200, shape)), 0.0, f"{shape.name} before onset")
    check(float(health_fraction(300, 100, 200, shape)), 1.0, f"{shape.name} at failure", 1e-12)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"seed": -1, "n_cycles": 1},
        {"seed": 0, "n_cycles": -1},
        {"seed": 0, "n_cycles": 1, "kind": DriftKind.CYLINDER_WEAR, "severity": 1.5, "life": 0},
        {"seed": 0, "n_cycles": 1, "kind": DriftKind.CYLINDER_WEAR, "severity": 0.9},
        {"seed": 0, "n_cycles": 1, "kind": DriftKind.VALVE_FLOW, "severity": 1.2},
        {"seed": 0, "n_cycles": 1, "kind": DriftKind.SENSOR_FOULING},
    ],
)
def test_invalid_line_specs_are_rejected(kwargs):
    with pytest.raises(ValueError):
        LineSpec(**kwargs)


# --- noise-free physics against hand calculations -----------------------------


def test_transfer_time_from_rest():
    line = one_line()
    check(float(line["true_transfer_s"][0]), HAND_TRANSFER_S, "true transfer", abs_=1e-5)
    # The crossing falls in the step (1.14, 1.15], seen by the PLC at 1.15 s.
    check(float(line["f1_transfer_s"][0]), 1.15, "PLC transfer", abs_=1e-6)


def test_stroke_time_without_cushion():
    # v = (A p - Fc) / b = (3.14e-4 x 5e5 - 20) / 900 = 0.1522222 m/s.
    # t = dead time + x_switch / v + m / b = 0.020 + 0.049 / 0.1522222 + 1.5 / 900
    #   = 0.020 + 0.3218978 + 0.0016667 = 0.3435645 s.
    params = dataclasses.replace(NOISE_FREE, cylinder=CylinderParams(cushion_factor=1.0))
    line = one_line(params=params)
    check(float(line["true_stroke_s"][0]), 0.3435645, "true stroke", abs_=2e-5)
    check(float(line["f2_stroke_s"][0]), 0.35, "PLC stroke", abs_=1e-6)


def test_fill_time_with_valve_and_sensor_lags():
    # Level ramp at 0.125 m/s delayed by the valve (tau_v = 0.020 s, exact solution).
    # The discrete sensor filter lags a ramp by L = dt a / (1 - a), a = e^(-0.01/0.03):
    # a = 0.7165313, L = 0.01 x 0.7165313 / 0.2834687 = 0.0252774 s.
    # t = 0.20 / 0.125 + 0.020 + 0.0252774 = 1.6452774 s, PLC sees it at 1.65 s.
    line = one_line()
    check(float(line["true_fill_s"][0]), 1.6452774, "true fill", abs_=2e-5)
    check(float(line["f3_fill_s"][0]), 1.65, "PLC fill", abs_=1e-6)
    check(float(line["f4_slope_m_s"][0]), 0.125, "slope", rel=1e-3)


def test_noise_free_sensors_agree():
    line = one_line()
    check(float(line["f5_sensor_gap_m"][1]), 0.0, "sensor gap", abs_=1e-5)
    check(float(line["f6_level_std_m"][1]), 0.0, "level std", abs_=1e-5)


def test_noise_free_cycles_repeat_after_the_first():
    line = simulate([LineSpec(seed=1, n_cycles=4)], NOISE_FREE).line(0)
    for name in ("f1_transfer_s", "f2_stroke_s", "f3_fill_s", "cycle_duration_s"):
        check(float(line[name][3]), float(line[name][1]), f"{name} cycle 3 vs 1", abs_=1e-6)


# --- failure calibration ------------------------------------------------------


@pytest.mark.parametrize(
    "kind", [DriftKind.CYLINDER_WEAR, DriftKind.CONVEYOR_FRICTION, DriftKind.VALVE_FLOW]
)
def test_failure_severity_hits_the_threshold(kind):
    severity = failure_severity(kind)
    ratio = float(degradation_ratio(kind, [severity])[0])
    check(ratio, FAILURE_RATIO[kind], f"{kind.name} ratio at failure", rel=2e-3)


def test_conveyor_failure_severity_against_hand_estimate():
    # Ignoring the coast of the belt between bottles: 1.4 x 1.15 = 1.61 s,
    # v = 0.40 / (1.61 - 0.15) = 0.274 m/s = 0.5 (1 - 0.2 m), so m = 2.26.
    check(failure_severity(DriftKind.CONVEYOR_FRICTION), 2.26, "conveyor severity", rel=0.02)


# --- reproducibility ----------------------------------------------------------


def _drift_spec(seed):
    return LineSpec(
        seed=seed,
        n_cycles=6,
        kind=DriftKind.VALVE_FLOW,
        onset=2,
        life=3,
        shape=DriftShape.LINEAR,
        severity=0.7,
    )


def test_a_line_gives_the_same_data_alone_or_in_a_batch():
    alone = simulate([_drift_spec(5)]).line(0)
    batch = simulate([_drift_spec(s) for s in (3, 4, 5, 6)]).line(2)
    for name, values in alone.items():
        assert np.array_equal(values, batch[name], equal_nan=True), f"ECHEC batch {name}"


def test_same_seed_same_data_other_seed_other_data():
    a = simulate([_drift_spec(5)]).line(0)
    b = simulate([_drift_spec(5)]).line(0)
    c = simulate([_drift_spec(6)]).line(0)
    assert np.array_equal(a["f6_level_std_m"], b["f6_level_std_m"]), "ECHEC same seed"
    assert not np.array_equal(a["f6_level_std_m"], c["f6_level_std_m"]), "ECHEC other seed"


# --- drifts and nuisances, noisy plant ------------------------------------------


_STEP_KINDS = (DriftKind.CYLINDER_WEAR, DriftKind.SENSOR_FOULING, DriftKind.VALVE_FLOW)


@functools.lru_cache(maxsize=1)
def _step_fault_batch(n_cycles=40, seed=21):
    """One healthy line and one line per step fault, same seed, one batch."""
    specs = [LineSpec(seed=seed, n_cycles=n_cycles)] + [
        LineSpec(
            seed=seed,
            n_cycles=n_cycles,
            kind=kind,
            onset=0,
            life=1,
            shape=DriftShape.STEP,
            severity=failure_severity(kind),
        )
        for kind in _STEP_KINDS
    ]
    return simulate(specs)


def _step_fault(kind):
    res = _step_fault_batch()
    healthy = res.line(0)
    faulty = res.line(1 + _STEP_KINDS.index(kind))
    # Skip the warm-up after the start (cycles_since_restart small).
    return healthy, faulty, slice(20, None)


def test_cylinder_wear_at_failure_slows_the_stroke_by_half():
    healthy, faulty, keep = _step_fault(DriftKind.CYLINDER_WEAR)
    ratio = float(np.mean(faulty["f2_stroke_s"][keep]) / np.mean(healthy["f2_stroke_s"][keep]))
    # Threshold 1.5 on the noise-free plant; noise and 10 ms quantisation allowed.
    check(ratio, 1.5, "stroke ratio", abs_=0.05)


def test_sensor_fouling_shows_up_as_a_sensor_gap():
    # The fouled sensor reads 4 mm too high, so the PLC stops 4 mm early:
    # the filling sensor still reads the set point, the check sensor 4 mm less.
    healthy, faulty, keep = _step_fault(DriftKind.SENSOR_FOULING)
    gap = float(np.mean(faulty["f5_sensor_gap_m"][keep]) - np.mean(healthy["f5_sensor_gap_m"][keep]))
    check(gap, 0.004, "sensor gap shift", abs_=0.0005)


def test_valve_flow_loss_lowers_the_slope():
    healthy, faulty, keep = _step_fault(DriftKind.VALVE_FLOW)
    ratio = float(np.mean(faulty["f4_slope_m_s"][keep]) / np.mean(healthy["f4_slope_m_s"][keep]))
    check(ratio, failure_severity(DriftKind.VALVE_FLOW), "slope ratio", abs_=0.02)


def test_pressure_spread_matches_the_parameter():
    # Cycle 0 of each line is a stationary draw: std = 2 % of 5 bar.
    # 400 lines: standard error of the std about 0.02 / sqrt(800) = 0.0007.
    res = simulate([LineSpec(seed=s, n_cycles=1) for s in range(400)])
    rel = res.columns["pressure_pa"][:, 0] / 5.0e5 - 1.0
    check(float(np.std(rel)), 0.02, "pressure spread", abs_=0.003)


def test_recipe_changes_and_restarts_follow_their_probabilities():
    nuis = dataclasses.replace(LineParams().nuisances, recipe_change_prob=1.0, stop_prob=1.0)
    params = dataclasses.replace(LineParams(), nuisances=nuis)
    line = one_line(LineSpec(seed=2, n_cycles=4), params)
    assert list(line["setpoint_m"]) == pytest.approx([0.20, 0.17, 0.20, 0.17]), (
        f"ECHEC recipes: obtenu {list(line['setpoint_m'])}"
    )
    assert list(line["cycles_since_restart"]) == [0, 0, 0, 0], "ECHEC restarts"


def test_a_stuck_conveyor_times_out_instead_of_hanging():
    # Load x 6 = 1.2 of the stall torque: the belt cannot move.
    spec = LineSpec(
        seed=1,
        n_cycles=1,
        kind=DriftKind.CONVEYOR_FRICTION,
        onset=0,
        life=1,
        shape=DriftShape.STEP,
        severity=6.0,
    )
    line = one_line(spec)
    assert line["timeout"][0] == 1.0, f"ECHEC timeout: obtenu {line['timeout'][0]}"
    assert math.isnan(line["f1_transfer_s"][0]), "ECHEC f1 should be NaN after a timeout"


def test_batch_is_much_faster_than_real_time():
    # Loose bound for a CI runner; the reported figure comes from the benchmark script.
    specs = [LineSpec(seed=s, n_cycles=5) for s in range(64)]
    start = time.perf_counter()
    res = simulate(specs)
    elapsed = time.perf_counter() - start
    simulated = float(np.nansum(res.columns["cycle_duration_s"]))
    assert simulated / elapsed >= 100.0, f"ECHEC speed: x{simulated / elapsed:.0f}, attendu >= x100"
