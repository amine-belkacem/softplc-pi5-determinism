"""100 ms traces and the live view (F11): the view reads, it never steers."""

from __future__ import annotations

import json
import threading
import urllib.error
import urllib.request
from pathlib import Path

import pytest

from softplc_lab import trace
from softplc_lab.simulator import Scenario, Simulator
from softplc_lab.view import LiveView

SCENARIOS = Path(__file__).resolve().parents[1] / "scenarios"

# Valve open for 1 s with nothing under the nozzle. First-order valve, tau 20 ms:
# integral of (1 - exp(-t/tau)) over 1 s = 1 - 0.02 (exp(-50) is nil) = 0.98 s,
# times 0.125 m/s = 0.1225 m of bottle level on the floor.
HAND_SPILL_1S_M = 0.1225


def check(got, expected, what, abs_=None):
    ok = got == expected if abs_ is None else got == pytest.approx(expected, abs=abs_)
    assert ok, f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"


def _plc(sim: Simulator, alive: int, valve: bool) -> None:
    sim.device.setValues(1, 0, [False, valve, False, False, False, False])
    sim.device.setValues(3, 0, [alive, 0])


# --- the trace ------------------------------------------------------------------


def test_one_sample_every_100_ms_at_rest_by_hand():
    sim = Simulator(Scenario(noisy=False))
    for _ in range(25):
        sim.tick()
    check(len(sim.samples), 2, "echantillons en 0,25 s")
    s = sim.samples[0]
    # First sample after 10 steps of 10 ms. Nothing drives the line: the bottle
    # waits at the entry (S1 = 1), the rods are in, the tank is at its 0.50 m start.
    want = {"t_s": 0.1, "step": 10, "sim_alive": 10, "s1_entry": 1, "s2_fill": 0,
            "clamp_retracted": 1, "eject_retracted": 1, "estop_ok": 1, "pb_stop_ok": 1,
            "conveyor_run": 0, "bottle_present": 1, "bottle_pos_m": 0.0, "tank_level_m": 0.5,
            "level_tank": 0.5, "good": 0, "rejected": 0, "faults": [], "link_up": 1,
            "watchdog": 0, "mode": None}  # fmt: skip
    check({k: s[k] for k in want}, want, "premier echantillon")


def test_trace_counts_the_liquid_spilled_on_the_floor():
    sim = Simulator(Scenario(noisy=False))
    for k in range(1, 101):
        _plc(sim, k, valve=True)
        sim.tick()
    check(sim.samples[-1]["spilled_m"], HAND_SPILL_1S_M, "liquide renverse en 1 s", abs_=1e-6)
    check(sim.samples[-1]["bottle_level_m"], 0.0, "rien dans la bouteille hors de la buse")


def test_faults_and_reference_mode_show_in_the_trace():
    sc = Scenario.load(SCENARIOS / "faults_tour.toml")
    sim = Simulator(sc, driver="reference")
    while sim.time_s < 111.0 - 1e-9:
        sim.tick()
    s = sim.samples[-1]
    # 111.0 s: the motor trip (110 s to 115 s) is in force and the line is in fault.
    check((s["faults"], s["motor_ok"], s["mode"], s["lamp_fault"]), (["motor_trip"], 0, "fault", 1), "panne moteur")


def test_trace_file_holds_the_header_and_the_same_samples(tmp_path):
    path = tmp_path / "run.jsonl"
    sim = Simulator(Scenario.load(SCENARIOS / "run.toml"), driver="reference")
    sim.scenario_name = "run.toml"
    sim.record_to(path)
    for _ in range(1000):
        sim.tick()
    sim.close_trace()
    head, samples = trace.read(path)
    check((head["format"], head["seed"], head["scenario"]), (trace.FORMAT, 1000, "run.toml"), "en-tete")
    check(head["geometry"]["gate_m"], 1.1, "porte de tri a 0,40 + 0,40 + 0,30 m")
    check(trace.fingerprint(samples), trace.fingerprint(sim.samples), "empreinte fichier = memoire")


# --- the view only reads ------------------------------------------------------------


def _run(n_steps: int, with_view: bool) -> tuple[str, Simulator, list]:
    sim = Simulator(Scenario.load(SCENARIOS / "faults_tour.toml"), driver="reference")
    answers: list = []
    if not with_view:
        for _ in range(n_steps):
            sim.tick()
        return trace.fingerprint(sim.samples), sim, answers
    view = LiveView(sim, port=0).start()
    stop = threading.Event()

    def browser() -> None:
        # Reads as fast as it can, and also tries to write.
        nxt = 0
        while not stop.is_set():
            r = json.load(urllib.request.urlopen(f"{view.url}samples?from={nxt}", timeout=5))
            nxt = r["next"]
            answers.append(r)
            for method in ("POST", "PUT", "DELETE"):
                req = urllib.request.Request(f"{view.url}samples", data=b"{}", method=method)
                try:
                    urllib.request.urlopen(req, timeout=5)
                    answers.append(("accepted", method))
                except urllib.error.HTTPError as e:
                    answers.append((e.code, method))

    t = threading.Thread(target=browser)
    t.start()
    try:
        for _ in range(n_steps):
            sim.tick()
    finally:
        stop.set()
        t.join(10)
        last = json.load(urllib.request.urlopen(f"{view.url}samples?from=0", timeout=5))
        view.stop()
    answers.append(last)
    return trace.fingerprint(sim.samples), sim, answers


def test_same_trace_with_the_view_on_and_off():
    """F11: a browser reading (and trying to write) changes nothing in the run."""
    off, _, _ = _run(6000, with_view=False)
    on, sim, answers = _run(6000, with_view=True)
    check(on, off, "empreinte SHA-256 vue allumee / eteinte")
    writes = [a for a in answers if isinstance(a, tuple)]
    assert writes, "ECHEC le navigateur n'a rien tente d'ecrire"
    check({code for code, _ in writes}, {405}, "ecritures refusees (405)")
    last = answers[-1]["samples"][-1]
    check((last["good"], last["rejected"]), (sim.line.good, sim.line.rejected), "compteurs affiches")


def test_view_serves_the_page_and_catches_up():
    sim = Simulator()
    for _ in range(1000):  # 100 samples
        sim.tick()
    view = LiveView(sim, port=0).start()
    try:
        page = urllib.request.urlopen(view.url, timeout=5).read().decode()
        js = urllib.request.urlopen(view.url + "view.js", timeout=5).read().decode()
        head = json.load(urllib.request.urlopen(view.url + "header", timeout=5))
        batch = json.load(urllib.request.urlopen(view.url + "samples?from=0", timeout=5))
        with pytest.raises(urllib.error.HTTPError) as missing:
            urllib.request.urlopen(view.url + "../secrets", timeout=5)
    finally:
        view.stop()
    assert "view.js" in page and "buildScene" in js, "ECHEC page ou script absent"
    check(head["driven_by"], "PLC over Modbus TCP", "qui pilote la ligne")
    # 100 samples, a view starting from 0 gets the last 50: indexes 50 to 99.
    check((batch["next"], len(batch["samples"]), batch["samples"][0]["step"]), (100, 50, 510), "rattrapage")
    check(missing.value.code, 404, "chemin inconnu")
