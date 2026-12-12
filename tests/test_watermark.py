"""Watermark input on the pump command (F17).

Checks of docs/SPEC.md F17: signal absent and signal present but zero both
bit-identical, known signal gives clamp(PI + signal, 0, 1), and the PI itself
untouched (its own tests, F9, are in test_tank.py and still run as they are).
"""

from __future__ import annotations

import dataclasses
import hashlib

import numpy as np
import pytest

from softplc_lab import trace
from softplc_lab.plant import LineParams, LineSpec, SortingParams, TankParams, simulate
from softplc_lab.plant import line as batch_line
from softplc_lab.plant import watermark as wm
from softplc_lab.simulator import Scenario, Simulator

# Noise-free start: the tank sits at its 0.50 m set point and the pump is off,
# so the PI gives 0 on scan 1. After that the pump has run, the level is above
# the set point and the PI stays clamped at 0 (PROCESS.md, tank loop).
# Asked signal 0.3, -0.2, 1.5, so the command sent is
#   scan 1: clamp(0 + 0.3)  = 0.3
#   scan 2: clamp(0 - 0.2)  = 0.0
#   scan 3: clamp(0 + 1.5)  = 1.0
HAND_SIGNAL = (0.3, -0.2, 1.5)
HAND_PUMP_CMD = (0.3, 0.0, 1.0)


def check(got, expected, what, abs_=None):
    ok = got == expected if abs_ is None else got == pytest.approx(expected, abs=abs_)
    assert ok, f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"


def line_params(noisy: bool = False) -> LineParams:
    base = LineParams()
    fixed = dataclasses.replace(base.nuisances, recipe_change_prob=0.0)
    return LineParams(tank=TankParams(), sorting=SortingParams(), nuisances=fixed, noisy=noisy)


def sha(result, skip=()) -> str:
    h = hashlib.sha256()
    for name in sorted(result.columns):
        h.update(name.encode())
        h.update(np.ascontiguousarray(result.columns[name]).tobytes())
    for name in sorted(result.trace or {}):
        if name in skip:
            continue
        h.update(name.encode())
        h.update(np.ascontiguousarray(result.trace[name]).tobytes())
    return h.hexdigest()


SPECS = [LineSpec(seed=41_000, n_cycles=6), LineSpec(seed=41_001, n_cycles=6)]
EXTRA = ("pump_pi", "pump_signal", "pump_cmd")


# --- absent and zero ----------------------------------------------------------------


def test_zero_signal_is_bit_identical_to_no_signal():
    params = line_params(noisy=True)
    off = simulate(SPECS, params, trace=True)
    zero = simulate(SPECS, params, trace=True, pump_signal=wm.Zero())
    check(sha(zero, skip=EXTRA), sha(off), "empreinte SHA-256 sans signal / signal nul")
    check(sorted(set(zero.trace) - set(off.trace)), sorted(EXTRA), "colonnes ajoutees a la trace")
    # A signal of 1e-9 must change the fingerprint, or the check above proves nothing.
    tiny = simulate(SPECS, params, trace=True, pump_signal=lambda t: 1e-9)
    assert sha(tiny, skip=EXTRA) != sha(off), "ECHEC 1e-9 ne change rien: le test ne voit rien"


def test_zero_signal_in_the_live_simulator():
    def run(signal) -> str:
        sim = Simulator(Scenario(seed=41_000, running_at_start=True), driver="reference", pump_signal=signal)
        for _ in range(3000):
            sim.tick()
        return trace.fingerprint([{k: v for k, v in s.items() if k != "pump_signal"} for s in sim.samples])

    check(run(wm.Zero()), run(None), "empreinte temps reel avec signal nul")


# --- known signal ---------------------------------------------------------------------


def test_known_signal_by_hand_in_the_batch():
    bl = batch_line._BatchLine(SPECS[:1], line_params(), pump_signal=wm.Table(HAND_SIGNAL))
    pi, asked, sent = [], [], []
    for _ in HAND_SIGNAL:
        bl.step()
        pi.append(float(bl.tk_pi[0]))
        asked.append(float(bl.tk_signal[0]))
        sent.append(float(bl.tk_cmd[0]))
    check(pi, [0.0, 0.0, 0.0], "sortie du PI")
    check(tuple(asked), HAND_SIGNAL, "signal demande")
    check(tuple(sent), HAND_PUMP_CMD, "commande de pompe envoyee", abs_=1e-15)


def test_known_signal_by_hand_in_the_live_simulator():
    sim = Simulator(
        Scenario(seed=41_000, noisy=False, running_at_start=True),
        driver="reference",
        pump_signal=wm.Table(HAND_SIGNAL),
    )
    sent = []
    for _ in range(len(HAND_SIGNAL) + 1):
        sim.tick()
        sent.append(sim.applied.pump_speed)
    # The command computed on a scan reaches the pump on the next one.
    check(tuple(sent[1:]), HAND_PUMP_CMD, "commande de pompe appliquee en temps reel", abs_=1e-15)


def test_whole_run_obeys_the_clamp_rule_on_every_line():
    sig = wm.Gaussian(sigma=[0.05, 0.5], seed=[7, 8])
    res = simulate(SPECS, line_params(noisy=True), trace=True, pump_signal=sig)
    keep = ~np.isnan(res.trace["t_s"])
    pi, asked, sent = (res.trace[k][keep] for k in EXTRA)
    assert np.array_equal(sent, np.clip(pi + asked, 0.0, 1.0)), "ECHEC commande != clamp(PI + signal)"
    # The 0.5 line is clamped often, the 0.05 line rarely: the clamp is really exercised.
    big = res.trace["pump_signal"][1][keep[1]]
    cut = res.trace["pump_cmd"][1][keep[1]] != res.trace["pump_pi"][1][keep[1]] + big
    assert cut.mean() > 0.2, f"ECHEC la saturation n'est pas exercee ({cut.mean():.2f})"
    # The signal reaches the tank: its level moves away from the run without signal.
    plain = simulate(SPECS, line_params(noisy=True), trace=True)
    n = min(plain.trace["level_tank"].shape[1], res.trace["level_tank"].shape[1])
    assert not np.allclose(plain.trace["level_tank"][:, :n], res.trace["level_tank"][:, :n], equal_nan=True)


def test_gaussian_is_reproducible_and_independent_per_line():
    t = np.full(2, 0.37)
    a, b = wm.Gaussian([0.1, 0.1], seed=[1, 2])(t), wm.Gaussian([0.1, 0.1], seed=[1, 2])(t)
    check(a.tolist(), b.tolist(), "meme graine, meme tirage")
    assert a[0] != a[1], "ECHEC deux graines, meme tirage"
    check(wm.Gaussian(0.1, seed=1, start_s=1.0)(np.array([0.99])).tolist(), [0.0], "avant le depart")


def test_signal_does_not_move_other_random_draws():
    # Noise on the sensors is keyed by scan, not drawn in sequence: turning the
    # signal on must leave the filling sensor noise of the first bottle as it is.
    params = line_params(noisy=True)
    a = batch_line._BatchLine(SPECS[:1], params)
    b = batch_line._BatchLine(SPECS[:1], params, pump_signal=wm.Gaussian(0.5, seed=3))
    a.step()
    b.step()
    check(a.level_readings()[0].tolist(), b.level_readings()[0].tolist(), "bruit du capteur de remplissage")


# --- refusals -------------------------------------------------------------------------


def test_bad_signals_are_refused():
    with pytest.raises(ValueError):
        simulate(SPECS, LineParams(sorting=SortingParams()), pump_signal=wm.Zero())  # no tank
    with pytest.raises(ValueError):
        simulate(SPECS, line_params(), pump_signal=lambda t: np.nan)
    with pytest.raises(ValueError):
        simulate(SPECS, line_params(), pump_signal=lambda t: np.zeros(3))  # 2 lines
    with pytest.raises(ValueError):
        Simulator(Scenario(), driver="plc", pump_signal=wm.Zero())
    with pytest.raises(ValueError):
        wm.Gaussian(-0.1)
