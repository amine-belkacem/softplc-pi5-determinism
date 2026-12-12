"""J3: every injected fault raises its alarm in time (F4), the emergency stop
cuts everything on the next scan (F6), a lost link reaches the safe state (F7).

Closed loop, software in the loop: the live simulator driven by the Python
reference sequence, tick by tick, no network. The ST program is checked
against the same reference scan by scan (generated vectors and replay), so
these limits hold for it too.

Each delay is measured from the moment the fault can first be seen (the step
that waits for the faulty switch starts, the sensor starts to lie...) to the
first scan where the alarm bit is set, and must stay under the delay of
AlarmParams + 200 ms (F4).
"""

import dataclasses

import pytest

from softplc_lab.live import Outputs
from softplc_lab.plant.line import Phase
from softplc_lab.sequence import Alarm, Mode
from softplc_lab.simulator import Scenario, Simulator

DT = 0.01
F4_MARGIN_S = 0.2
# Delays fixed with the J3 design (docs/PROCESS.md), written here by hand so
# that a delay changed in the code cannot move the test with it.
LIMIT_S = {
    "clamp": 1.5, "eject": 2.0, "exit_jam": 1.5, "to_gate": 2.0, "to_exit": 2.0,
    "sensor": 0.1, "comm": 0.1,
}  # fmt: skip


@dataclasses.dataclass(frozen=True)
class FaultScenario(Scenario):
    foam_prob: float = 0.0

    def params(self):
        p = super().params()
        return dataclasses.replace(p, sorting=dataclasses.replace(p.sorting, foam_prob=self.foam_prob))


def run(toml: str, seconds: float, foam: float = 0.0, watchdog_s: float = 0.5):
    sc = dataclasses.replace(FaultScenario.from_toml(toml), foam_prob=foam)
    sim = Simulator(sc, driver="reference", watchdog_s=watchdog_s)
    ref = sim.reference
    rows = []
    for _ in range(round(seconds / DT)):
        phase_before = ref.phase
        inp = sim.tick()
        rows.append(
            {
                "t": round(sim.time_s, 6),
                "phase": phase_before,
                "mode": ref.mode,
                "alarms": int(ref.alarms),
                "out": sim._ref_out,
                "applied": sim.applied,
                "inp": inp,
            }
        )
    return rows


def first(rows, cond, after=0.0):
    for r in rows:
        if r["t"] > after and cond(r):
            return r
    return None


def alarm_row(rows, bit):
    r = first(rows, lambda r: r["alarms"] & int(bit))
    assert r is not None, f"ECHEC alarme {bit!r} jamais levee"
    return r


def check_delay(name, delay_s, limit_s):
    assert delay_s <= limit_s + F4_MARGIN_S, (
        f"ECHEC {name}: obtenu={delay_s:.2f} s attendu<={limit_s + F4_MARGIN_S:.2f} s (delai + 200 ms)"
    )


START = '[[press]]\nbutton = "start"\nat_s = 0.5\n'


# --- F6: emergency stop ------------------------------------------------------


@pytest.mark.parametrize("at_s", [2.0, 4.0, 6.0])  # transfer in, filling, unclamp/transfer out
def test_f6_emergency_stop_cuts_every_actuator_on_the_next_scan(at_s):
    rows = run(f'seed = 1600\n{START}[[press]]\nbutton = "estop"\nat_s = {at_s}\nhold_s = 1.0\n', at_s + 0.5)
    k = next(i for i, r in enumerate(rows) if not r["inp"].estop_ok)
    # The PLC answers on the scan that reads the button; the actuators get it on the next step.
    check = rows[k + 1]["applied"]
    want = Outputs(lamp_fault=True, alarms=int(Alarm.ESTOP))
    assert check == want, f"ECHEC sorties au scan suivant l'AU: obtenu={check} attendu={want}"
    assert rows[k - 1]["applied"].lamp_run, "ECHEC la ligne devait tourner avant l'AU"


# --- F4: one scenario per fault ----------------------------------------------


def test_f4_motor_trip_same_scan():
    rows = run(f'seed = 1601\n{START}[[fault]]\nkind = "motor_trip"\nstart_s = 3.0\nend_s = 5.0\n', 4.0)
    r = alarm_row(rows, Alarm.MOTOR_TRIP)
    seen = first(rows, lambda r: not r["inp"].motor_ok)
    check_delay("thermique", r["t"] - seen["t"], 0.0)
    assert r["out"] == Outputs(lamp_fault=True, alarms=int(Alarm.MOTOR_TRIP)), f"ECHEC sorties {r['out']}"


def test_f4_clamp_jam():
    rows = run(f'seed = 1602\n{START}[[fault]]\nkind = "clamp_jam"\nstart_s = 0.0\n', 6.0)
    r = alarm_row(rows, Alarm.CLAMP_JAM)
    clamp = first(rows, lambda r: r["phase"] == Phase.CLAMP)
    delay = r["t"] - clamp["t"] + DT
    check_delay("verin de bridage", delay, LIMIT_S["clamp"])
    assert delay >= LIMIT_S["clamp"] - 1e-9, f"ECHEC alarme trop tot: {delay:.2f} s"


def test_f4_eject_jam():
    # Every bottle foams, so the first one is rejected and the ejector moves.
    rows = run(f'seed = 1603\n{START}[[fault]]\nkind = "eject_jam"\nstart_s = 0.0\n', 12.0, foam=1.0)
    r = alarm_row(rows, Alarm.EJECT_JAM)
    eject = first(rows, lambda r: r["phase"] == Phase.EJECT)
    check_delay("ejecteur", r["t"] - eject["t"] + DT, LIMIT_S["eject"])


def test_f4_exit_jam():
    rows = run(f'seed = 1604\n{START}[[fault]]\nkind = "exit_jam"\nstart_s = 3.0\nend_s = 9.0\n', 6.0)
    r = alarm_row(rows, Alarm.EXIT_JAM)
    s5 = first(rows, lambda r: r["inp"].s5_good)
    check_delay("bourrage sortie", r["t"] - s5["t"] + DT, LIMIT_S["exit_jam"])


def test_f4_valve_leak():
    # A 10 % leak, i.e. about 12 mm/s with the valve closed.
    rows = run(f'seed = 1605\n{START}[[fault]]\nkind = "valve_leak"\nstart_s = 2.0\nleak = 0.1\n', 12.0)
    r = alarm_row(rows, Alarm.VALVE_LEAK)
    # Raised at the end of the first SETTLE that starts after the leak: within one cycle + 0.5 s.
    settle = first(rows, lambda r: r["phase"] == Phase.SETTLE, after=2.0)
    assert settle is not None, "ECHEC aucune stabilisation apres la fuite"
    check_delay("fuite de vanne", r["t"] - settle["t"] + DT, 0.5)
    assert r["phase"] == Phase.SETTLE, f"ECHEC alarme hors stabilisation: etape {r['phase']}"


@pytest.mark.parametrize(
    ("sensor", "value", "alarm", "limit_s"),
    [
        ("S2_FILL", False, Alarm.SENSOR_STUCK, LIMIT_S["sensor"]),  # the bottle reaches S3 unseen
        ("S3_CHECK", True, Alarm.SENSOR_STUCK, LIMIT_S["sensor"]),  # S3 on during TRANSFER_IN
        ("S4_GATE", False, Alarm.TO_GATE, LIMIT_S["to_gate"]),
        # The bottle leaves unseen, the next one reaches S2 while the line still
        # waits in TO_EXIT: whichever comes first, within the TO_EXIT delay.
        ("S5_GOOD", False, Alarm.TO_EXIT | Alarm.SENSOR_STUCK, LIMIT_S["to_exit"]),
        ("CLAMP_RETRACTED", True, Alarm.SENSOR_STUCK, 0.0),  # both clamp switches on when extended
    ],
)
def test_f4_stuck_sensor(sensor, value, alarm, limit_s):
    rows = run(
        f'seed = 1606\n{START}[[fault]]\nkind = "sensor_stuck"\nstart_s = 0.0\n'
        f'sensor = "{sensor}"\nvalue = {str(value).lower()}\n',
        15.0,
    )
    r = alarm_row(rows, alarm)
    # The fault shows from the first scan where the sensor's lie matters.
    if alarm is Alarm.TO_GATE:
        start = first(rows, lambda r: r["phase"] == Phase.TO_GATE)
    elif alarm & Alarm.TO_EXIT:
        start = first(rows, lambda r: r["phase"] == Phase.TO_EXIT)
    elif sensor == "S2_FILL":
        start = first(rows, lambda r: r["inp"].s3_check)
    elif sensor == "S3_CHECK":
        start = first(rows, lambda r: r["mode"] is not Mode.STOPPED)
    else:
        start = first(rows, lambda r: r["inp"].clamp_extended)
    check_delay(f"capteur {sensor} bloque a {int(value)}", r["t"] - start["t"] + DT, limit_s)
    assert r["mode"] is Mode.FAULT, "ECHEC la ligne doit passer en defaut"


# --- F7: lost link ------------------------------------------------------------


def test_f7_lost_link_reaches_the_safe_state():
    # Amendment A9: 100 ms on both sides in software in the loop.
    rows = run(
        f'seed = 1607\n{START}[[fault]]\nkind = "comm_loss"\nstart_s = 3.0\nend_s = 4.0\n',
        4.5,
        watchdog_s=0.1,
    )
    lost = first(rows, lambda r: r["t"] > 3.0)
    safe = first(rows, lambda r: r["applied"] == Outputs(), after=3.0)
    assert safe is not None, "ECHEC sorties jamais remises a zero"
    # The remote I/O drops the outputs after 100 ms, plus 3 polling periods (F7, A9).
    check_delay("etat sur cote E/S", safe["t"] - lost["t"] + DT - F4_MARGIN_S, LIMIT_S["comm"] + 3 * DT)
    r = alarm_row(rows, Alarm.COMM_LOSS)
    check_delay("alarme COMM_LOSS cote automate", r["t"] - lost["t"] + DT - F4_MARGIN_S, LIMIT_S["comm"] + 3 * DT)
    after = rows[-1]
    assert after["mode"] is Mode.FAULT, "ECHEC l'automate doit rester en defaut jusqu'a l'acquittement"
