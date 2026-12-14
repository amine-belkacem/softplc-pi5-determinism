"""Analysis of the SCADA measurements (J4, F5 and F8), by hand."""

from pathlib import Path

from softplc_lab import scada_check as sc
from softplc_lab.simulator import Scenario

ROOT = Path(__file__).resolve().parents[1]


def test_merge_and_states_by_hand():
    # ESTOP (bit 0): raised at 1 s, acknowledged at 2 s while active, cleared at 3 s
    active = [(1.0, 1), (3.0, 0)]
    unacked = [(1.0, 1), (2.0, 0)]
    line = sc.merge(active, unacked)
    got = sc.states(line)["ESTOP"]
    assert got == [(1, 1), (1, 0), (0, 0)], f"ECHEC obtenu={got}"
    assert sc.states(line)["MOTOR_TRIP"] == [(0, 0)], "ECHEC une autre alarme a bouge"


def test_f5_delay_by_hand():
    plc = [(10.00, 0), (10.50, 1), (12.00, 3)]  # ESTOP at 10.5 s, MOTOR_TRIP at 12 s
    fuxa = [(10.80, 1), (12.95, 3)]
    rows = {r["alarm"]: r for r in sc.f5_delays(plc, fuxa, {"ESTOP": [3.0, 10.45]})}
    assert rows["ESTOP"]["delay_s"] == 0.3 and rows["MOTOR_TRIP"]["delay_s"] == 0.95, f"ECHEC obtenu={rows}"
    assert rows["ESTOP"]["delay_from_input_s"] == 0.35, f"ECHEC obtenu={rows['ESTOP']}"


def test_reference_sequences_of_the_bench_scenario():
    want = sc.expected(Scenario.load(ROOT / "scenarios" / "scada_f5_f8.toml"))
    # Two emergency stops: acknowledged after release, then while pressed.
    assert want["ESTOP"] == [(0, 0), (1, 1), (0, 1), (0, 0), (1, 1), (1, 0), (0, 0)], f"ECHEC {want['ESTOP']}"
    assert want["MOTOR_TRIP"] == [(0, 0), (1, 1), (0, 1), (0, 0)], f"ECHEC {want['MOTOR_TRIP']}"
    assert want["EXIT_JAM"][:2] == [(0, 0), (1, 1)], f"ECHEC {want['EXIT_JAM']}"


def test_verdict_leaves_out_comm_loss_and_lists_what_the_bench_added():
    report = {
        "f5": {"events": [
            {"alarm": "ESTOP", "delay_s": 0.12, "delay_from_input_s": 0.19},
            {"alarm": "COMM_LOSS", "delay_s": 10.3},  # T1 read through the lost link
        ]},
        "f8": {"got": {"ESTOP": [[0, 0], [1, 1], [0, 0]], "COMM_LOSS": [[0, 0], [1, 1]]},
               "want": {"ESTOP": [[0, 0], [1, 1], [0, 0]]}},
    }
    r = sc.verdict(report)
    assert (r["f5"]["ok"], r["f5"]["max_delay_s"], r["f5"]["not_measured"]) == (True, 0.12, ["COMM_LOSS"]), r["f5"]
    assert (r["f8"]["ok"], r["f8"]["added_by_the_bench"]) == (True, ["COMM_LOSS"]), r["f8"]
    report["f8"]["got"]["ESTOP"] = [[0, 0], [1, 1], [0, 1]]  # history ends unacknowledged
    assert sc.verdict(report)["f8"]["ok"] is False, "ECHEC une sequence differente doit echouer"
