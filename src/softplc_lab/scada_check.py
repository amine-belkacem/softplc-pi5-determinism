"""Measure the SCADA against the PLC on the bench (J4): F5 and F8.

    softplc-scada-check --scenario scenarios/scada_f5_f8.toml --fuxa http://127.0.0.1:1881 \
        --out results/j4/scada_f5_f8.json

Runs the scenario on the real-time simulator, driven by the PLC over Modbus,
while FUXA is connected to the PLC over OPC UA. Every time is taken on the
PC's clock, so the Pi's clock never enters:

* T1: the simulator sees the bit rise in the ALARMS register the PLC writes
  (a Modbus poll after the PLC raised it: T1 is late by at most one poll,
  which makes the measured delay a little shorter than the real one);
* T0, for the emergency stop and the thermal trip: the input changes in the
  simulator; the PLC raises those alarms on the scan that reads it;
* T2: FUXA receives the new value of alarms_active: the time FUXA stores
  with it in its history (DAQ). Nothing polls FUXA during the run: its API
  allows 1000 requests per 5 minutes, and a 20 ms poll ran into it.

F5 holds when T2 - T1 <= 1 s for every alarm; T2 - T0 is reported as an
upper bound that includes the Modbus link. The lamps of the synoptic are
bound to that value; the browser's own display time can be added with
``--browser`` (a JSON list written by the page).

F8: FUXA's history of alarms_active and alarms_unacked, turned into the
sequence of ISA-18.2 states of every alarm, must equal the sequence the
Python reference gives on the same scenario in closed loop (the ST program
equals it scan by scan). Only the order of states is compared, after the
first acknowledgement: the bench's timing is not the simulator's.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path

from .sequence import Alarm
from .simulator import Scenario, Simulator

F5_LIMIT_S = 1.0
# COMM_LOSS rises when the Modbus link is cut, so T1 (read through that same
# link) is not when the PLC raised it: its delay is not measured.
F5_NOT_MEASURED = {"COMM_LOSS"}
COMPARE_FROM_S = 25.0  # after the first acknowledgement of the scenario


def _get(url: str):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read())


def _tag_values(fuxa: str, ids: list[str]):
    q = urllib.parse.quote(json.dumps(ids))
    return {v["id"]: v for v in _get(f"{fuxa}/api/getTagValue?ids={q}")}


def _daq(fuxa: str, ids: list[str], t_from_ms: int, t_to_ms: int):
    q = urllib.parse.quote(json.dumps({"sids": ids, "from": t_from_ms, "to": t_to_ms}))
    return _get(f"{fuxa}/api/daq?query={q}")


def states(timeline: list[tuple[float, int, int]]) -> dict[str, list[tuple[int, int]]]:
    """Per alarm, the sequence of (active, unacked) states, repeats collapsed."""
    out = {}
    for bit in Alarm:
        seq: list[tuple[int, int]] = []
        for _, act, unack in timeline:
            s = (int(bool(act & bit)), int(bool(unack & bit)))
            if not seq or seq[-1] != s:
                seq.append(s)
        out[bit.name] = seq
    return out


SAME_CHANGE_S = 0.15  # two words changed by one scan reach the history a few ms apart


def merge(active: list[tuple[float, int]], unacked: list[tuple[float, int]]) -> list[tuple[float, int, int]]:
    """Two value histories into one timeline of (time, active, unacked).

    Changes less than SAME_CHANGE_S apart are one change: the PLC updates both
    words on the same scan, but they reach the history separately. A real
    state that short would be lost; at the OPC UA rate (100 ms) none is seen.
    """
    events = sorted([(t, "a", v) for t, v in active] + [(t, "u", v) for t, v in unacked])
    a = u = 0
    line: list[tuple[float, int, int]] = []
    for t, which, v in events:
        if which == "a":
            a = v
        else:
            u = v
        if line and t - line[-1][0] < SAME_CHANGE_S:
            line[-1] = (line[-1][0], a, u)
        else:
            line.append((t, a, u))
    return line


def expected(scenario: Scenario) -> dict[str, list[tuple[int, int]]]:
    """The reference sequence, closed loop, after COMPARE_FROM_S."""
    sim = Simulator(scenario, driver="reference")
    ref = sim.reference
    line = []
    while sim.time_s < scenario.duration_s - 1e-9:
        sim.tick()
        if sim.time_s >= COMPARE_FROM_S:
            line.append((sim.time_s, int(ref.active), int(ref.unacked)))
    return states(line)


def f5_delays(plc_alarms: list[tuple[float, int]], fuxa_active: list[tuple[float, int]],
              inputs: dict[str, list[float]]) -> list[dict]:
    """For every bit that rises in ALARMS: T1, T2 and the delays."""
    out = []
    before = 0
    for t1, word in plc_alarms:
        risen = word & ~before
        before = word
        for bit in Alarm:
            if not risen & bit:
                continue
            t2 = next((t for t, v in fuxa_active if t >= t1 - 0.5 and v & bit), None)
            row = {"alarm": bit.name, "t1": t1, "t2": t2, "delay_s": None if t2 is None else round(t2 - t1, 3)}
            # the last time the input went bad before this rise (one per occurrence)
            t0 = max((t for t in inputs.get(bit.name, []) if t <= t1), default=None)
            if t0 is not None and t2 is not None:
                row["t0"] = t0
                row["delay_from_input_s"] = round(t2 - t0, 3)
            out.append(row)
    return out


def run(scenario_path: Path, fuxa: str, host: str, port: int) -> dict:
    scenario = Scenario.load(scenario_path)
    sim = Simulator(scenario, driver="plc")
    plc_alarms: list[tuple[float, int]] = []
    inputs: dict[str, list[float]] = {"ESTOP": [], "MOTOR_TRIP": []}
    stop = threading.Event()

    def watch_plc():
        last = None
        was_ok = {"ESTOP": True, "MOTOR_TRIP": True}
        while not stop.is_set():
            if not sim.watchdog_tripped:
                a = int(sim.applied.alarms)
                if a != last:
                    plc_alarms.append((time.time(), a))
                    last = a
            inp = sim.inputs
            if inp is not None:
                for name, ok in (("ESTOP", inp.estop_ok), ("MOTOR_TRIP", inp.motor_ok)):
                    if was_ok[name] and not ok:
                        inputs[name].append(time.time())
                    was_ok[name] = ok
            time.sleep(0.002)

    t_start = time.time()
    sim.start(host, port)
    threads = [threading.Thread(target=watch_plc, daemon=True)]
    for t in threads:
        t.start()
    print(f"scenario running for {scenario.duration_s:.0f} s on {host}:{port}")
    sim.wait()
    stop.set()
    sim.stop()
    t_end = time.time()

    time.sleep(3.0)  # let FUXA store the last values
    daq = None
    for _ in range(10):  # a refused request must not lose the run
        try:
            daq = _daq(fuxa, ["t_alarms_active", "t_alarms_unacked"], int(t_start * 1000), int(t_end * 1000) + 3000)
            break
        except OSError as e:
            print(f"FUXA history not read ({e}), trying again in 30 s")
            time.sleep(30)
    if daq is None:
        raise RuntimeError("FUXA's history could not be read")
    hist = {}
    for sid, series in zip(("t_alarms_active", "t_alarms_unacked"), daq):
        hist[sid] = sorted((p["dt"] / 1000.0, int(p["value"])) for p in series if p.get("value") is not None)
    # The scenario clock started with the simulator; compare after the first acknowledgement.
    t_cmp = t_start + COMPARE_FROM_S
    line = [x for x in merge(hist["t_alarms_active"], hist["t_alarms_unacked"]) if x[0] >= t_cmp]
    got, want = states(line), expected(scenario)
    fuxa_active = hist["t_alarms_active"]
    f5 = [r for r in f5_delays(plc_alarms, fuxa_active, inputs) if r["t1"] >= t_cmp]
    report = {
        "scenario": scenario_path.name,
        "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(t_start)),
        "f5": {"limit_s": F5_LIMIT_S, "events": f5},
        "f8": {
            "got": {k: v for k, v in got.items() if len(v) > 1 or v != [(0, 0)]},
            "want": {k: v for k, v in want.items() if len(v) > 1 or v != [(0, 0)]},
        },
        "raw": {"plc_alarms": plc_alarms, "fuxa_active": hist["t_alarms_active"],
                "fuxa_unacked": hist["t_alarms_unacked"], "inputs": inputs},
        "history_points": {k: len(v) for k, v in hist.items()},
        "stats": sim.stats.__dict__,
    }
    return verdict(report)


def verdict(report: dict) -> dict:
    """F5 and F8 verdicts from the measured events and sequences (can be rerun on a report).

    F5: every alarm whose rise is measurable must reach FUXA within 1 s.
    F8: every alarm the scenario raises in the reference must follow the same
    ISA-18.2 sequence in FUXA's history. Alarms the bench adds by itself (a
    link that stalls, and what follows from it) are listed, not hidden: they
    are not in the scenario, so they cannot be compared with it.
    """
    f5, f8 = report["f5"], report["f8"]
    measured = [r for r in f5["events"] if r["alarm"] not in F5_NOT_MEASURED]
    delays = [r["delay_s"] for r in measured if r["delay_s"] is not None]
    f5["not_measured"] = sorted({r["alarm"] for r in f5["events"]} & F5_NOT_MEASURED)
    f5["max_delay_s"] = max(delays) if delays else None
    f5["max_delay_from_input_s"] = max((r["delay_from_input_s"] for r in measured if "delay_from_input_s" in r),
                                       default=None)
    f5["missing"] = [r["alarm"] for r in measured if r["delay_s"] is None]
    f5["ok"] = bool(delays) and max(delays) <= F5_LIMIT_S and not f5["missing"]
    got, want = f8["got"], f8["want"]
    f8["compared"] = sorted(want)
    f8["equal"] = sorted(k for k in want if [list(x) for x in got.get(k, [])] == [list(x) for x in want[k]])
    f8["added_by_the_bench"] = sorted(set(got) - set(want))
    f8["ok"] = f8["equal"] == f8["compared"]
    return report


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scenario", type=Path, required=True)
    ap.add_argument("--reevaluate", action="store_true", help="recompute the verdicts of --out without running")
    ap.add_argument("--fuxa", default="http://127.0.0.1:1881")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5020)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    if args.reevaluate:
        report = verdict(json.loads(args.out.read_text(encoding="utf-8")))
    else:
        report = run(args.scenario, args.fuxa, args.host, args.port)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    f5, f8 = report["f5"], report["f8"]
    print(f"F5: max delay {f5['max_delay_s']} s (from the input {f5['max_delay_from_input_s']} s), "
          f"not measured {f5['not_measured']} -> {'OK' if f5['ok'] else 'ECHEC'}")
    print(f"F8: equal {f8['equal']} of {f8['compared']}, added by the bench {f8['added_by_the_bench']}"
          f" -> {'OK' if f8['ok'] else 'ECHEC'}")
    return 0 if f5["ok"] and f8["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
