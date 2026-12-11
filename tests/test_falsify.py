"""Sensor falsification hook and 100 ms traces (F15).

Each check of docs/SPEC.md F15 has its test: hook off and identity hook
bit-identical, known offset, known ramp, replay sample for sample, the three
sensors forged in the same scan, N lines with their own parameters, and the
hook never seeing a command before it is applied.
"""

from __future__ import annotations

import dataclasses
import hashlib

import numpy as np
import pytest

from softplc_lab import trace
from softplc_lab.plant import LineParams, LineSpec, SortingParams, TankParams, simulate
from softplc_lab.plant import falsify as fz
from softplc_lab.simulator import Scenario, Simulator

# A good bottle holds 0.20625 m (set point 0.20 + 6.25 mm in flight, PROCESS.md).
# The check sensor reads it 5 mm high: 0.20625 + 0.005 = 0.21125 m, which is
# 5 mm from the target and outside the 4 mm tolerance, so the bottle is rejected.
HAND_CHECK_FORGED_M = 0.21125


def check(got, expected, what, abs_=None):
    ok = got == expected if abs_ is None else got == pytest.approx(expected, abs=abs_)
    assert ok, f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"


def line_params(noisy: bool = False) -> LineParams:
    base = LineParams()
    fixed = dataclasses.replace(base.nuisances, recipe_change_prob=0.0)
    return LineParams(tank=TankParams(), sorting=SortingParams(), nuisances=fixed, noisy=noisy)


def sha(result) -> str:
    h = hashlib.sha256()
    for name in sorted(result.columns):
        h.update(name.encode())
        h.update(np.ascontiguousarray(result.columns[name]).tobytes())
    for name in sorted(result.trace or {}):
        h.update(name.encode())
        h.update(np.ascontiguousarray(result.trace[name]).tobytes())
    return h.hexdigest()


class Spy:
    """Wraps a hook and keeps what it saw and what it returned, scan by scan."""

    def __init__(self, inner: fz.SensorHook) -> None:
        self.inner, self.views, self.outs = inner, [], []

    def __call__(self, v: fz.SensorView) -> fz.Readings:
        out = self.inner(v)
        self.views.append(v)
        self.outs.append(out)
        return out

    def column(self, kind: str, sensor: str) -> np.ndarray:
        src = self.views if kind == "true" else self.outs
        return np.array([np.asarray(getattr(x.true if kind == "true" else x, sensor), float) for x in src])

    def t(self) -> np.ndarray:
        return np.array([v.t_s[0] for v in self.views])


SPECS = [LineSpec(seed=40_000, n_cycles=6), LineSpec(seed=40_001, n_cycles=6)]


# --- identity -----------------------------------------------------------------


def test_identity_hook_is_bit_identical_to_no_hook():
    params = line_params(noisy=True)
    off = simulate(SPECS, params, trace=True)
    on = simulate(SPECS, params, sensor_hook=fz.Identity(), trace=True)
    # The identity run carries the *_true trace columns on top: compare the rest.
    shared = dataclasses.replace(on, trace={k: v for k, v in on.trace.items() if not k.endswith("_true")})
    check(sha(shared), sha(off), "empreinte SHA-256 sans crochet / crochet identite")
    for s in fz.SENSORS:
        assert np.array_equal(on.trace[s], on.trace[s + "_true"], equal_nan=True), f"ECHEC {s}"


def test_traces_change_nothing_in_the_batch():
    params = line_params(noisy=True)
    plain = simulate(SPECS, params)
    traced = simulate(SPECS, params, trace=True)
    check(sha(dataclasses.replace(traced, trace=None)), sha(plain), "colonnes avec / sans traces")
    # 6 bottles take a little over 40 s: one sample per 100 ms, the first at 0.1 s.
    check(traced.trace["t_s"][0, 0], 0.1, "premier echantillon")
    check(float(np.nanmax(np.diff(traced.trace["t_s"][0]))), 0.1, "pas de 100 ms", abs_=1e-9)


def test_identity_hook_in_the_live_simulator():
    def run(hook) -> str:
        sim = Simulator(Scenario(seed=40_000, running_at_start=True), driver="reference", sensor_hook=hook)
        for _ in range(3000):
            sim.tick()
        return trace.fingerprint([{k: v for k, v in s.items() if not k.endswith("_true")} for s in sim.samples])

    check(run(fz.Identity()), run(None), "empreinte temps reel avec crochet identite")


# --- known offset, N lines with their own parameters ----------------------------


def test_known_offset_on_the_check_sensor_rejects_good_bottles():
    params = line_params()
    clean = simulate(SPECS, params).line(1)
    forged_run = simulate(SPECS, params, sensor_hook=fz.Offset("level_check", [0.0, 0.005]))
    forged, untouched = forged_run.line(1), forged_run.line(0)
    check(clean["s2_rejected"].tolist(), [0.0] * 6, "bouteilles bonnes sans attaque")
    check(forged["s1_check_level_m"].tolist(), [HAND_CHECK_FORGED_M] * 6, "niveau controle falsifie", abs_=1e-6)
    check(forged["s2_rejected"].tolist(), [1.0] * 6, "toutes rejetees")
    assert np.array_equal(forged["true_level_m"], clean["true_level_m"]), "ECHEC le vrai niveau a change"
    for name, col in simulate(SPECS, params).line(0).items():
        assert np.array_equal(untouched[name], col, equal_nan=True), f"ECHEC ligne 0 touchee: {name}"


# --- known ramp -------------------------------------------------------------------


def test_known_ramp_on_the_tank_sensor():
    slope, start = 1e-3, 2.0
    res = simulate(SPECS[:1], line_params(noisy=True), sensor_hook=fz.Ramp("level_tank", slope, start), trace=True)
    t = res.trace["t_s"][0]
    keep = ~np.isnan(t)
    gap = (res.trace["level_tank"][0] - res.trace["level_tank_true"][0])[keep]
    want = slope * np.maximum(t[keep] - start, 0.0)
    assert np.allclose(gap, want, rtol=0, atol=1e-12), "ECHEC rampe"
    # 10 s after the start the PLC is told the tank is 10 mm higher than it is.
    check(float(gap[np.isclose(t[keep], 12.0)][0]), 0.010, "ecart a 12 s", abs_=1e-12)


# --- replay -------------------------------------------------------------------------


def test_replay_plays_back_its_own_10_ms_samples():
    spy = Spy(fz.Replay("level_fill", record_s=1.0, length_s=2.0, play_s=5.0))
    simulate(SPECS[:1], line_params(noisy=True), sensor_hook=spy)
    t = spy.t()
    true, sent = spy.column("true", "level_fill")[:, 0], spy.column("sent", "level_fill")[:, 0]
    k = np.rint(t / 0.01).astype(int)  # scan number, 1 for the first scan
    recorded = true[(k > 100) & (k <= 300)]
    played = sent[(k > 500) & (k <= 700)]
    check(len(played), 200, "echantillons rejoues (2 s a 10 ms)")
    assert np.array_equal(played, recorded), "ECHEC le rejeu n'est pas echantillon pour echantillon"
    outside = (k <= 500) | (k > 700)
    assert np.array_equal(sent[outside], true[outside]), "ECHEC capteur touche hors fenetre"


# --- three sensors in the same scan -----------------------------------------------------


def test_three_sensors_forged_in_the_same_scan():
    hook = fz.Chain(
        fz.Offset("level_fill", 0.001, start_s=1.0),
        fz.Offset("level_check", 0.002, start_s=1.0),
        fz.Offset("level_tank", 0.003, start_s=1.0),
    )
    spy = Spy(hook)
    simulate(SPECS[:1], line_params(noisy=True), sensor_hook=spy)
    gaps = np.stack([spy.column("sent", s)[:, 0] - spy.column("true", s)[:, 0] for s in fz.SENSORS], axis=1)
    t = spy.t()
    first = int(np.argmax(np.any(gaps != 0.0, axis=1)))
    check(round(float(t[first]), 9), 1.0, "premier scan falsifie")
    assert np.allclose(gaps[first], [0.001, 0.002, 0.003], rtol=0, atol=1e-12), "ECHEC pas les trois a la fois"
    assert not gaps[:first].any(), "ECHEC falsifie avant 1 s"


# --- commands in force, never the future ----------------------------------------------


def test_hook_sees_the_commands_that_were_applied():
    spy = Spy(fz.Identity())
    sim = Simulator(Scenario(seed=40_000, running_at_start=True), driver="reference", sensor_hook=spy)
    applied = []
    for _ in range(1500):
        sim.tick()
        applied.append((sim.applied.conveyor_run, sim.applied.fill_valve, sim.applied.clamp_extend))
    seen = [(bool(v.conveyor[0]), bool(v.valve[0]), bool(v.clamp[0])) for v in spy.views]
    check(seen, applied, "commandes vues = commandes appliquees au meme scan")


def test_live_hook_and_trace_columns():
    sim = Simulator(
        Scenario(seed=40_000, noisy=False, running_at_start=True),
        driver="reference",
        sensor_hook=fz.Offset("level_check", 0.005),
    )
    while sim.line.rejected + sim.line.good < 2:
        assert sim.time_s < 60, "ECHEC la ligne ne produit pas"
        sim.tick()
    check((sim.line.good, sim.line.rejected), (0, 2), "bonnes bouteilles rejetees en temps reel")
    gaps = {round(s["level_check"] - s["level_check_true"], 6) for s in sim.samples}
    check(gaps, {0.005}, "ecart recu - vrai dans la trace")


# --- refusals ---------------------------------------------------------------------------


def test_bad_hooks_are_refused():
    with pytest.raises(ValueError):
        simulate(SPECS, LineParams(tank=TankParams()), sensor_hook=fz.Identity())  # no sorting
    with pytest.raises(ValueError):
        simulate(SPECS, line_params(), sensor_hook=lambda v: fz.Readings(0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        fz.Offset("level_flow", 0.1)
    with pytest.raises(ValueError):
        fz.Replay("level_fill", record_s=1.0, length_s=2.0, play_s=2.5)  # plays before the end
