"""J4: ISA-18.2 alarm states in the PLC, acknowledgement, tank warnings.

States of one alarm, from (active, unacknowledged):
  (1, 1) active, unacknowledged    (1, 0) active, acknowledged
  (0, 1) cleared, unacknowledged   (0, 0) normal
The ALARMS register is active OR unacknowledged. Closed loop, simulator and
reference sequence, no network.
"""

import dataclasses

from softplc_lab.sequence import Alarm, Mode
from softplc_lab.simulator import Scenario, Simulator

E = int(Alarm.ESTOP)


def make(toml: str):
    sim = Simulator(Scenario.from_toml(toml), driver="reference")
    return sim, sim.reference


def until(sim, t):
    while sim.time_s < t - 1e-9:
        sim.tick()


def state(ref, bit):
    return (int(ref.active) & bit != 0, int(ref.unacked) & bit != 0)


def check(got, want, what):
    assert got == want, f"ECHEC {what}: obtenu={got!r} attendu={want!r}"


START = 'seed = 1900\n[[press]]\nbutton = "start"\nat_s = 0.5\n'


def test_acknowledged_while_active_then_returns_to_normal_by_itself():
    sim, ref = make(START + '[[press]]\nbutton = "estop"\nat_s = 2.0\nhold_s = 2.0\n'
                    '[[press]]\nbutton = "ack"\nat_s = 3.0\n')
    until(sim, 2.05)
    check(state(ref, E), (True, True), "AU enfonce: actif non acquitte")
    check(ref.mode, Mode.FAULT, "mode")
    until(sim, 3.05)
    check(state(ref, E), (True, False), "acquitte pendant l'AU: actif acquitte")
    check(int(ref.alarms), E, "registre ALARMS = actif OU non acquitte")
    check(ref.mode, Mode.FAULT, "toujours en defaut tant que l'AU est enfonce")
    until(sim, 4.05)
    check(state(ref, E), (False, False), "AU relache apres acquittement: normal")
    check(int(ref.alarms), 0, "registre ALARMS vide")
    check(ref.mode, Mode.STOPPED, "a l'arret, attend un front de depart")


def test_cleared_before_acknowledgement_stays_until_acknowledged():
    sim, ref = make(START + '[[press]]\nbutton = "estop"\nat_s = 2.0\nhold_s = 0.5\n'
                    '[[press]]\nbutton = "ack"\nat_s = 4.0\n')
    until(sim, 3.0)
    check(state(ref, E), (False, True), "AU relache sans acquittement: efface non acquitte")
    check(ref.mode, Mode.FAULT, "toujours en defaut")
    until(sim, 4.05)
    check(state(ref, E), (False, False), "apres acquittement: normal")
    check(ref.mode, Mode.STOPPED, "a l'arret")


def test_a_new_occurrence_needs_a_new_acknowledgement():
    sim, ref = make(START + '[[press]]\nbutton = "estop"\nat_s = 2.0\nhold_s = 2.0\n'
                    '[[press]]\nbutton = "ack"\nat_s = 3.0\n'
                    '[[press]]\nbutton = "estop"\nat_s = 5.0\nhold_s = 0.5\n')
    until(sim, 4.5)
    check(state(ref, E), (False, False), "premiere occurrence acquittee et effacee")
    until(sim, 5.05)
    check(state(ref, E), (True, True), "nouvelle occurrence: de nouveau non acquittee")


def test_event_alarm_clears_on_acknowledgement():
    sim, ref = make(START + '[[fault]]\nkind = "clamp_jam"\nstart_s = 0.0\nend_s = 5.0\n'
                    '[[press]]\nbutton = "ack"\nat_s = 6.0\n')
    bit = int(Alarm.CLAMP_JAM)
    until(sim, 5.5)
    check(state(ref, bit), (True, True), "verin bloque: evenement actif non acquitte")
    until(sim, 6.05)
    check(state(ref, bit), (False, False), "acquitte: normal")


def test_tank_set_point_from_the_scada_raises_a_warning_without_stopping():
    sim, ref = make(START)
    until(sim, 5.0)
    ref.tank_setpoint_m = 0.85  # what the SCADA writes, above the 0.80 m warning
    bit = int(Alarm.TANK_HIGH)
    while not int(ref.alarms) & bit:
        assert sim.time_s < 120.0, "ECHEC le niveau n'atteint jamais 0,80 m"
        sim.tick()
    level = sim.inputs.level_tank
    assert level > 0.80, f"ECHEC alarme levee a {level:.4f} m, attendu > 0,80 m"
    check(state(ref, bit), (True, True), "niveau haut: actif non acquitte")
    check(ref.mode, Mode.RUNNING, "un avertissement n'arrete pas la ligne")
    check(int(ref.alarms) & 0x1FFF, 0, "aucune alarme qui arrete la ligne")
