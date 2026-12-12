"""The real-time simulator: registers, watchdog, scenarios, and the real server.

Register values are computed by hand from docs/IO_MAP.md (shown next to each
check). The network tests run a real pymodbus server on localhost and talk to
it with a real client, as OpenPLC's Modbus master will.
"""

from __future__ import annotations

import dataclasses
import socket
import time
from pathlib import Path

import numpy as np
import pytest
from pymodbus.client import ModbusTcpClient

from softplc_lab import io_map as io
from softplc_lab.live import FaultKind, Inputs, Outputs
from softplc_lab.plant import DriftKind, LineSpec, simulate
from softplc_lab.sequence import Bottle
from softplc_lab.simulator import (
    Scenario,
    Simulator,
    Window,
    input_bits,
    input_words,
    output_registers,
    outputs_from,
)

SCENARIOS = Path(__file__).resolve().parents[1] / "scenarios"

# 0.20625 m / 1e-5 m per count = 20625 counts (good-bottle level, docs/PROCESS.md)
HAND_LEVEL_FILL_COUNT = 20625


def check(got, expected, what, abs_=0.0):
    assert got == pytest.approx(expected, abs=abs_), (
        f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"
    )


def some_inputs(**changes) -> Inputs:
    base = {f.name: False for f in dataclasses.fields(Inputs)}
    base.update(level_fill=0.0, level_check=0.0, level_tank=0.0)
    base.update(changes)
    return Inputs(**base)


# --- registers <-> physical values --------------------------------------------


def test_input_words_by_hand():
    inp = some_inputs(level_fill=0.20625, level_check=-0.00003, level_tank=0.5)
    words = input_words(inp, sim_alive=65536 + 7)
    # LEVEL_FILL  0.20625 / 1e-5 = 20625
    # LEVEL_CHECK -0.00003 / 1e-5 = -3 -> two's complement 65536 - 3 = 65533
    # LEVEL_TANK  0.5 / 1e-4 = 5000
    # SIM_ALIVE   65543 mod 65536 = 7
    check(words, [HAND_LEVEL_FILL_COUNT, 65533, 5000, 7], "registres d'entree")


def test_input_bits_follow_the_addresses():
    # S2_FILL is address 1, ESTOP_OK address 11, PB_ACK address 14 (the last one).
    bits = input_bits(some_inputs(s2_fill=True, estop_ok=True, pb_ack=True))
    check(len(bits), 15, "nombre d'entrees TOR")
    check([i for i, b in enumerate(bits) if b], [1, 11, 14], "bits a 1")


def test_outputs_from_registers_by_hand():
    # coils: CONVEYOR_RUN (0), CLAMP_EXTEND (2), LAMP_RUN (4); PUMP_SPEED 2500 x 1e-4 = 0.25;
    # ALARMS 0b101 = 5 read as it is
    out = outputs_from([True, False, True, False, True, False], [7, 2500, 5])
    want = Outputs(conveyor_run=True, clamp_extend=True, lamp_run=True, pump_speed=0.25, alarms=5)
    check(out, want, "sorties lues")


def test_output_registers_by_hand():
    coils, words = output_registers(Outputs(fill_valve=True, pump_speed=0.35, alarms=0x8001), plc_alive=65537)
    check(coils, [False, True, False, False, False, False], "bobines")
    # PLC_ALIVE 65537 mod 65536 = 1; PUMP_SPEED 0.35 / 1e-4 = 3500; ALARMS 0x8001 = 32769
    check(words, [1, 3500, 32769], "registres de sortie")


# --- the step, without the network ---------------------------------------------


def test_sim_alive_counts_steps_and_wraps():
    sim = Simulator()
    sim.sim_alive = 65534
    sim.tick()
    check(sim.read(io.Table.INPUT_WORD)[io.SIM_ALIVE.address], 65535, "SIM_ALIVE avant debordement")
    sim.tick()
    check(sim.read(io.Table.INPUT_WORD)[io.SIM_ALIVE.address], 0, "SIM_ALIVE apres debordement")


def _plc_writes(sim: Simulator, alive: int) -> None:
    sim.device.setValues(1, 0, [True, False, False, False, True, False])  # coils
    sim.device.setValues(3, 0, [alive, 2500])  # holding registers


def test_watchdog_cuts_the_outputs_when_plc_alive_stands_still():
    sim = Simulator(watchdog_s=0.5)  # 0.5 s / 10 ms = 50 steps
    for k in range(1, 11):
        _plc_writes(sim, alive=k)
        sim.tick()
    check(sim.applied.conveyor_run, True, "tapis commande par l'automate")
    check(sim.applied.pump_speed, 0.25, "pompe commandee par l'automate")
    # The counter stops at 10. The next 50 steps still see it moving less than
    # 0.5 s ago; the 51st is past the delay and gets the safe state.
    for _ in range(50):
        sim.tick()
    check(sim.applied.conveyor_run, True, "tapis encore commande a 0,50 s")
    sim.tick()
    check(sim.applied, Outputs(), "etat sur apres 0,51 s sans PLC_ALIVE")
    check(sim.stats.watchdog_trips, 1, "declenchements du chien de garde")
    _plc_writes(sim, alive=11)
    sim.tick()
    check(sim.applied.conveyor_run, True, "reprise des que le compteur repart")


def test_the_line_stays_still_without_a_plc():
    sim = Simulator()
    for _ in range(200):
        sim.tick()
    check(sim.line.bottle_position_m, 0.0, "bouteille immobile sans automate")


def test_reference_driver_fills_the_output_tables():
    sim = Simulator(Scenario(noisy=False, running_at_start=True), driver="reference")
    for _ in range(5):
        sim.tick()
    coils = sim.read(io.Table.OUTPUT_BIT)
    words = sim.read(io.Table.OUTPUT_WORD)
    check(coils[io.CONVEYOR_RUN.address], True, "tapis visible dans les bobines")
    check(words[io.PLC_ALIVE.address], 5, "PLC_ALIVE du programme de reference")


@pytest.mark.parametrize(
    "drift",
    [{}, {"kind": "cylinder_wear", "onset": 2, "life": 8, "severity": 2.0}],
    ids=["healthy", "cylinder wear"],
)
def test_real_time_simulator_gives_the_batch_features(drift):
    """F13: drifts in the simulator, same per-bottle features as the batch run."""
    n = 10
    scenario = Scenario(seed=1001, running_at_start=True, drift=drift)
    sim = Simulator(scenario, driver="reference")
    while len(sim.reference.bottles) < n:
        assert sim.time_s < 400, "ECHEC la ligne ne produit pas"
        sim.tick()
    spec = dataclasses.replace(scenario.spec(), n_cycles=n)
    batch = simulate([spec], scenario.params()).line(0)
    for field in dataclasses.fields(Bottle):
        if field.name != "interrupted":
            live = np.array([getattr(b, field.name) for b in sim.reference.bottles], np.float32)
            assert np.array_equal(live, batch[field.name]), f"ECHEC {field.name}"


def test_same_seed_same_registers():
    """F1 on the simulator: two runs of one scenario write the same registers."""

    def run() -> list:
        sim = Simulator(Scenario.load(SCENARIOS / "run.toml"), driver="reference")
        seen = []
        for _ in range(1500):
            sim.tick()
            seen.append(tuple(sim.read(io.Table.INPUT_WORD)) + tuple(sim.read(io.Table.INPUT_BIT)))
        return seen

    assert run() == run(), "ECHEC deux executions de la meme graine different"


# --- scenarios --------------------------------------------------------------------


def test_fault_tour_scenario_loads():
    sc = Scenario.load(SCENARIOS / "faults_tour.toml")
    check(sc.seed, 1001, "graine")
    check([f.kind for f in sc.faults], [FaultKind.CLAMP_JAM, FaultKind.MOTOR_TRIP], "pannes")
    check(sc.comm_loss, (Window(150.0, 153.0),), "coupure de liaison")
    # start; ack + start; estop + ack + start; ack + start = 1 + 2 + 3 + 2
    check(len(sc.presses), 8, "appuis operateur")


def test_scenario_drift_and_stuck_sensor_from_toml():
    sc = Scenario.from_toml(
        """
        seed = 40000
        [drift]
        kind = "sensor_fouling"
        onset = 3
        life = 10
        severity = 0.004
        [[fault]]
        kind = "sensor_stuck"
        sensor = "s2_fill"
        value = false
        start_s = 1.0
        """
    )
    spec = sc.spec()
    check((spec.kind, spec.onset, spec.life, spec.severity), (DriftKind.SENSOR_FOULING, 3, 10, 0.004), "derive")
    check((sc.faults[0].sensor, sc.faults[0].value), ("S2_FILL", False), "capteur colle")


@pytest.mark.parametrize(
    "text",
    [
        "seed = 60000",  # LLM project range ends at 59999
        "seed = 999",
        "colour = 'red'",
        "[drift]\nspeed = 2",
        "[[press]]\nbutton = 'reset'\nat_s = 1.0",
        "[[fault]]\nkind = 'comm_loss'\nstart_s = 2.0\nend_s = 1.0",
    ],
)
def test_bad_scenarios_are_refused(text):
    with pytest.raises(ValueError):
        Scenario.from_toml(text)


def test_operator_presses_are_held_then_released():
    sc = Scenario.from_toml("[[press]]\nbutton = 'start'\nat_s = 0.1\nhold_s = 0.2")
    sim = Simulator(sc)
    pressed = []
    for _ in range(40):
        sim.tick()
        pressed.append(sim.inputs.pb_start)
    # Held from 0.10 s to 0.30 s: steps starting at t = 0.10 ... 0.29, i.e. steps 11 to 30.
    check([i + 1 for i, p in enumerate(pressed) if p], list(range(11, 31)), "pas ou Marche est appuye")


# --- the real server ---------------------------------------------------------------


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _client(port: int) -> ModbusTcpClient:
    client = ModbusTcpClient("127.0.0.1", port=port, timeout=0.5, retries=0)
    assert client.connect(), "ECHEC connexion au simulateur"
    return client


def _wait_sim(sim: Simulator, t_s: float) -> None:
    deadline = time.monotonic() + 10.0
    while sim.time_s < t_s:
        assert time.monotonic() < deadline, "ECHEC le simulateur n'avance pas"
        time.sleep(0.01)


def test_server_serves_the_map_in_real_time():
    port = _free_port()
    sim = Simulator(Scenario(noisy=False, running_at_start=True), driver="reference")
    with sim.start(port=port):
        client = _client(port)
        try:
            first = client.read_input_registers(0, count=4).registers
            t0 = time.perf_counter()
            time.sleep(1.0)
            second = client.read_input_registers(0, count=4).registers
            elapsed = time.perf_counter() - t0
            coils = client.read_coils(0, count=6).bits[:6]
            bits = client.read_discrete_inputs(0, count=15).bits[:15]
        finally:
            client.close()
    steps = (second[3] - first[3]) % 65536
    # 10 ms steps: about 100 per second; the margin covers a busy CI runner.
    check(steps / elapsed, 100.0, "pas par seconde", abs_=15.0)
    # Tank starts at its 0.50 m set point and the PI holds it: 5000 counts, 2 mm margin.
    check(second[io.LEVEL_TANK.address], 5000, "niveau cuve en points", abs_=20)
    check(coils[io.LAMP_RUN.address], True, "voyant marche lu par Modbus")
    check(bits[io.ESTOP_OK.address], True, "arret d'urgence au repos (contact NF)")
    check(sim.stats.resyncs, 0, "resynchronisations")


def test_plc_writes_reach_the_actuators_and_the_watchdog_trips():
    port = _free_port()
    sim = Simulator(watchdog_s=0.2)
    with sim.start(port=port):
        client = _client(port)
        try:
            for k in range(1, 31):  # a PLC writing every 10 ms for 0.3 s
                client.write_coils(0, [True, False, False, False, True, False])
                client.write_registers(0, [k, 2500])
                time.sleep(0.01)
            check(sim.applied.conveyor_run, True, "tapis commande par Modbus")
            check(sim.applied.pump_speed, 0.25, "pompe commandee par Modbus")
            time.sleep(0.5)  # silent for more than 0.2 s
            check(sim.applied, Outputs(), "etat sur sans automate")
            check(sim.watchdog_tripped, True, "chien de garde")
        finally:
            client.close()


def test_comm_loss_silences_the_server_then_it_comes_back():
    port = _free_port()
    sc = Scenario(noisy=False, comm_loss=(Window(0.5, 1.5),))
    sim = Simulator(sc)
    with sim.start(port=port):
        _wait_sim(sim, 0.2)
        client = _client(port)
        check(client.read_input_registers(0, count=4).isError(), False, "lecture avant la coupure")
        client.close()
        _wait_sim(sim, 1.0)
        probe = ModbusTcpClient("127.0.0.1", port=port, timeout=0.3, retries=0)
        check(probe.connect(), False, "connexion pendant la coupure")
        probe.close()
        _wait_sim(sim, 2.0)
        client = _client(port)
        try:
            alive = client.read_input_registers(io.SIM_ALIVE.address, count=1).registers[0]
        finally:
            client.close()
    # The plant kept running during the outage: about 200 steps at 2 s.
    check(alive, 200, "SIM_ALIVE apres la coupure", abs_=20)
    check(sim.stats.server_restarts, 1, "redemarrages du serveur")
