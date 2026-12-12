"""The live line: same physics as the batch, plus faults, buttons and stops."""

import dataclasses
from collections import deque

import numpy as np
import pytest

from softplc_lab.live import Fault, FaultKind, LiveLine, Outputs
from softplc_lab.plant import (
    DriftKind,
    LineParams,
    LineSpec,
    SortingParams,
    TankParams,
    simulate,
)
from softplc_lab.plant.line import Phase
from softplc_lab.sequence import Alarm, Bottle, Mode, ReferenceSequence

SAFE = Outputs()

# 10 % leak at the nominal 0.125 m/s: 0.0125 m/s with the valve closed.
HAND_LEAK_M_PER_S = 0.0125


def check(got, expected, what, abs_=0.0):
    assert got == pytest.approx(expected, abs=abs_), (
        f"ECHEC {what}: obtenu {got!r}, attendu {expected!r}"
    )


def full_line(noisy=False, **sorting):
    base = LineParams()
    # The PLC is told the recipe by the operator, so no random recipe change here.
    fixed = dataclasses.replace(base.nuisances, recipe_change_prob=0.0)
    return LineParams(
        tank=TankParams(), sorting=SortingParams(**sorting), nuisances=fixed, noisy=noisy
    )


class Bench:
    """A live line and the reference sequence, wired together."""

    def __init__(self, faults=(), spec=None, params=None, running=True, delay=0):
        self.params = params or full_line()
        self.line = LiveLine(spec or LineSpec(seed=1000, n_cycles=1), self.params, faults)
        self.plc = ReferenceSequence(self.params, self.line.setpoint_m, running=running)
        self.out = self.plc.outputs()
        # delay: scans before an output reaches the process, like a polled link
        self.wire = deque([self.out] * delay)

    def scan(self):
        self.wire.append(self.out)
        inputs = self.line.step(self.wire.popleft())
        # SIM_ALIVE moves every step, as the simulator writes it (J3: the PLC
        # watches it for a lost link).
        self.inputs = dataclasses.replace(inputs, sim_alive=self.line.scans % 65536)
        self.out = self.plc.scan(self.inputs)

    def seconds(self, s):
        for _ in range(round(s / 0.01)):
            self.scan()

    def until(self, condition, limit_s=60.0):
        while not condition():
            assert self.line.time_s < limit_s, "ECHEC condition jamais atteinte"
            self.scan()


# --- same physics as the batch (F13) -----------------------------------------


@pytest.mark.parametrize(
    "spec",
    [
        LineSpec(seed=1000, n_cycles=12),
        LineSpec(1001, 12, DriftKind.CYLINDER_WEAR, onset=2, life=8, severity=2.0),
        LineSpec(1002, 12, DriftKind.SENSOR_FOULING, onset=2, life=8, severity=0.004),
    ],
    ids=["healthy", "cylinder wear", "sensor fouling"],
)
def test_live_run_gives_the_same_features_as_the_batch(spec):
    params = full_line(noisy=True, foam_prob=0.2)
    batch = simulate([spec], params).line(0)
    bench = Bench(spec=spec, params=params)
    bench.until(lambda: len(bench.plc.bottles) == spec.n_cycles, limit_s=400)
    for field in dataclasses.fields(Bottle):
        if field.name != "interrupted":
            live = np.array([getattr(b, field.name) for b in bench.plc.bottles], np.float32)
            assert np.array_equal(live, batch[field.name]), f"ECHEC {field.name}"
    check(bench.line.rejected, int(batch["true_in_bin"].sum()), "bouteilles au rebut")


# --- operator ----------------------------------------------------------------


def test_nothing_moves_until_start_is_pressed():
    bench = Bench(running=False)
    bench.seconds(1.0)
    check(bench.line.bottle_position_m, 0.0, "bouteille immobile avant Marche")
    bench.line.operator.start = True
    bench.seconds(1.0)
    assert bench.line.bottle_position_m > 0.2, "ECHEC la ligne ne demarre pas"


def test_stop_button_finishes_the_bottle_then_stops():
    bench = Bench()
    bench.seconds(3.0)
    bench.line.operator.stop = True
    bench.until(lambda: bench.plc.mode is Mode.STOPPED)
    check((bench.line.good, len(bench.plc.bottles)), (1, 1), "bouteille en cours terminee")
    bench.seconds(5.0)
    check(bench.line.good, 1, "plus aucune bouteille apres l'arret")


@pytest.mark.parametrize("phase", [Phase.TRANSFER_IN, Phase.FILL, Phase.SETTLE, Phase.TO_EXIT])
def test_emergency_stop_cuts_every_actuator_then_the_line_recovers(phase):
    bench = Bench()
    bench.until(lambda: bench.plc.phase == phase)
    bench.seconds(0.1)
    bench.line.operator.estop = True
    bench.scan()
    # Everything off on that very scan, only the fault lamp and the ESTOP alarm bit (bit 0).
    check(bench.out, Outputs(lamp_fault=True, alarms=1), "sorties au scan de l'arret d'urgence")

    # Released, but neither acknowledged nor restarted: still stopped.
    bench.line.operator.estop = False
    bench.seconds(1.0)
    # The alarm stays latched until acknowledged (J3).
    check(bench.out, Outputs(lamp_fault=True, alarms=1), "pas de redemarrage tout seul")
    bench.line.operator.ack = True
    bench.scan()
    bench.line.operator.start = True
    bench.until(lambda: bench.plc.bottles)
    assert bench.plc.bottles[0].interrupted, "ECHEC bouteille interrompue non signalee"
    check((bench.line.good, bench.line.rejected), (1, 0), "bouteille finie correctement")


# --- discrete faults: the symptom seen at the terminals ------------------------


def test_valve_leak_raises_the_level_with_the_valve_closed():
    bench = Bench()
    bench.until(lambda: bench.plc.phase == Phase.UNCLAMP)  # valve closed for 0.5 s
    bench.line.faults = (Fault(FaultKind.VALVE_LEAK, start_s=0.0, leak=0.1),)
    before = bench.line.bottle_level_m
    for _ in range(100):
        bench.line.step(SAFE)
    check(bench.line.bottle_level_m - before, HAND_LEAK_M_PER_S, "fuite en 1 s", abs_=1e-6)


def test_motor_trip_stops_the_belt_whatever_the_plc_asks():
    line = LiveLine(
        LineSpec(seed=1000, n_cycles=1), full_line(), [Fault(FaultKind.MOTOR_TRIP, 0.5, 2.0)]
    )
    run = Outputs(conveyor_run=True)
    for _ in range(50):
        assert line.step(run).motor_ok
    tripped = line.step(run)
    assert not tripped.motor_ok, "ECHEC contact thermique encore ferme"
    at_trip = line.bottle_position_m
    for _ in range(149):  # 50 + 1 + 149 = 200 scans done: 2.00 s
        line.step(run)
    # Speed after 0.51 s: 0.4 (1 - e^(-0.5/0.15)) e^(-0.01/0.15) = 0.36085 m/s.
    # It then coasts v x tau = 0.36085 x 0.15 = 0.05413 m.
    check(line.bottle_position_m - at_trip, 0.05413, "distance d'arret", abs_=1e-5)
    assert line.step(run).motor_ok, "ECHEC relais non rearme a 2 s"


@pytest.mark.parametrize(
    ("kind", "phase", "foam", "alarm"),
    [
        (FaultKind.CLAMP_JAM, Phase.CLAMP, 0.0, Alarm.CLAMP_JAM),  # bit 4 = 16
        (FaultKind.EJECT_JAM, Phase.EJECT, 1.0, Alarm.EJECT_JAM),  # bit 8 = 256
    ],
)
def test_jammed_cylinder_never_reaches_its_switch(kind, phase, foam, alarm):
    bench = Bench([Fault(kind, start_s=0.0)], params=full_line(foam_prob=foam))
    bench.until(lambda: bench.plc.mode is Mode.FAULT)
    check(bench.plc.phase, phase, "etape bloquee")
    assert not (bench.inputs.clamp_extended or bench.inputs.eject_extended)
    check(bench.out, Outputs(lamp_fault=True, alarms=int(alarm)), "sorties en defaut")


def test_exit_jam_blocks_the_line_and_clears():
    bench = Bench([Fault(FaultKind.EXIT_JAM, start_s=1.0, end_s=20.0)])
    bench.until(lambda: bench.plc.mode is Mode.FAULT)
    # S5 covered from 1.0 s, 150 scans of 10 ms -> EXIT_JAM at 2.5 s.
    check(bench.line.time_s, 2.5, "instant de l'alarme bourrage", abs_=1e-9)
    bench.until(lambda: bench.line.time_s >= 19.0)
    assert bench.inputs.s5_good, "ECHEC S5 doit rester couvert"
    check(bench.line.good, 0, "aucune sortie pendant le bourrage")
    # J3: S5 covered for 150 scans raises EXIT_JAM (bit 10) and stops the line.
    check(bench.plc.mode, Mode.FAULT, "ligne arretee par le bourrage")
    check(int(bench.plc.alarms), int(Alarm.EXIT_JAM), "alarme bourrage sortie (bit 10 = 1024)")
    bench.seconds(1.5)  # jam lifted at 20 s
    bench.line.operator.ack = True
    bench.scan()
    bench.line.operator.ack = False
    bench.line.operator.start = True
    bench.until(lambda: bench.line.good == 1, limit_s=40.0)
    check(bench.plc.mode, Mode.RUNNING, "la ligne repart apres acquittement")


def test_sensor_stuck_at_zero_times_out():
    bench = Bench([Fault(FaultKind.SENSOR_STUCK, 0.0, sensor="S2_FILL", value=False)])
    s3_seen = None
    while bench.plc.mode is not Mode.FAULT:
        assert bench.line.time_s < 10.0, "ECHEC aucun defaut en 10 s"
        bench.scan()
        if s3_seen is None and bench.inputs.s3_check:
            s3_seen = bench.line.time_s
    check(bench.plc.phase, Phase.TRANSFER_IN, "etape bloquee")
    # S2 never sees the bottle, which rolls on to S3 while the line still waits
    # in TRANSFER_IN: a bottle where none can be, for 10 scans -> SENSOR_STUCK,
    # before the 3 s TRANSFER_IN delay.
    check(int(bench.plc.alarms), int(Alarm.SENSOR_STUCK), "alarme capteur (bit 12 = 4096)")
    check(bench.line.time_s, s3_seen + 0.09, "10 scans apres S3", abs_=1e-9)
    assert bench.line.time_s < 3.0, "ECHEC plus tard que le delai TRANSFER_IN"


def test_sensor_stuck_at_one_fills_without_a_bottle():
    bench = Bench([Fault(FaultKind.SENSOR_STUCK, 0.0, sensor="S2_FILL", value=True)])
    bench.until(lambda: bench.plc.phase == Phase.FILL)
    bench.seconds(1.0)
    check(bench.line.bottle_level_m, 0.0, "le liquide tombe a cote")


# --- physics the batch never needs --------------------------------------------


def test_pushing_with_no_bottle_at_the_gate_rejects_nothing():
    line = LiveLine(LineSpec(seed=1000, n_cycles=1), full_line())
    for _ in range(100):
        line.step(Outputs(eject_extend=True))
    check((line.rejected, line.good), (0, 0), "verin dans le vide")


def test_a_forgotten_valve_overflows_the_bottle_at_its_height():
    line = LiveLine(LineSpec(seed=1000, n_cycles=1), full_line())
    while not line.step(Outputs(conveyor_run=True)).s2_fill:
        pass
    for _ in range(400):
        line.step(Outputs(fill_valve=True))
    check(line.bottle_level_m, 0.26, "niveau au debordement", abs_=1e-9)


@pytest.mark.parametrize(("delay", "rejected"), [(0, False), (3, False), (4, True)])
def test_link_delay_overfills_the_bottle(delay, rejected):
    # The valve stays open `delay` scans longer: 0.125 m/s x 0.010 s = 1.25 mm
    # per scan. 3 scans: 3.75 mm, inside the 4 mm tolerance. 4 scans: 5 mm.
    bench = Bench(delay=delay)
    bench.until(lambda: bench.plc.phase == Phase.TO_GATE)
    check(bench.line.bottle_level_m, 0.20625 + delay * 0.00125, "niveau", abs_=1e-6)
    check(bench.plc._reject, rejected, f"rejet avec {delay} scans de retard")


@pytest.mark.parametrize(
    "kwargs",
    [
        {"kind": FaultKind.SENSOR_STUCK, "start_s": 0.0},
        {"kind": FaultKind.SENSOR_STUCK, "start_s": 0.0, "sensor": "NOPE", "value": True},
        {"kind": FaultKind.SENSOR_STUCK, "start_s": 0.0, "sensor": "S2_FILL"},
        {"kind": FaultKind.CLAMP_JAM, "start_s": 0.0, "sensor": "S2_FILL"},
        {"kind": FaultKind.CLAMP_JAM, "start_s": 5.0, "end_s": 5.0},
        {"kind": FaultKind.VALVE_LEAK, "start_s": 0.0, "leak": 0.0},
    ],
)
def test_invalid_faults_are_refused(kwargs):
    with pytest.raises(ValueError):
        Fault(**kwargs)
