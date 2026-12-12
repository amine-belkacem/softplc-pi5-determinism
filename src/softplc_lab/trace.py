"""100 ms traces of a simulator run: one format for the live view, the online
demo and the other projects (docs/SPEC.md, F11, F12, F15).

A trace is a JSON Lines file. The first line is the header (format, seed,
scenario, driver, geometry of the line, commit and date). Every other line is
one instantaneous sample, taken every 10 steps of 10 ms:

* ``t_s``, ``step``, ``sim_alive``;
* what the PLC received: every field of ``live.Inputs`` (bits as 0/1);
* what the actuators got: every field of ``live.Outputs``;
* the truth the PLC never sees: bottle position and level, both cylinder
  rods, tank level, and the damage (``spilled_m``, ``overflow_m3``,
  ``tank_dry``);
* counters ``good`` and ``rejected``, the faults in force, the link state,
  and with the reference driver its mode and phase.

The samples only depend on the scenario, so their SHA-256 is the fingerprint
of a run (F1, F11). The header carries the date and commit, and stays out of
the fingerprint.
"""

from __future__ import annotations

import hashlib
import json
import subprocess
from dataclasses import asdict
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING

from .live import BOTTLE_HEIGHT_M, ENTRY_WINDOW_M, SENSOR_WINDOW_M

if TYPE_CHECKING:
    from .simulator import Simulator

FORMAT = "softplc-trace/1"
SAMPLE_STEPS = 10  # 10 x 10 ms = 100 ms
_M = 6  # decimals kept: micrometres, and 1e-6 for the pump command


def _bits_and_values(obj) -> dict:
    return {k: (int(v) if isinstance(v, bool) else round(float(v), _M)) for k, v in asdict(obj).items()}


def git_commit(repo: Path | None = None) -> str:
    try:
        out = subprocess.run(
            ["git", "describe", "--always", "--dirty", "--abbrev=7"],
            cwd=repo or Path(__file__).resolve().parent,
            capture_output=True,
            text=True,
            timeout=5,
            check=True,
        )
        return out.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def header(sim: Simulator, scenario_name: str = "") -> dict:
    p = sim.line.params
    cv, so = p.conveyor, p.sorting
    check_m = cv.distance_in_m + cv.distance_out_m
    gate_m = check_m + so.distance_gate_m
    return {
        "format": FORMAT,
        "sample_s": round(SAMPLE_STEPS * sim.dt, 6),
        "seed": sim.scenario.seed,
        "scenario": scenario_name,
        "driver": sim.driver,
        "driven_by": "Python reference sequence (no PLC)" if sim.driver == "reference" else "PLC over Modbus TCP",
        "geometry": {
            "entry_window_m": ENTRY_WINDOW_M,
            "sensor_window_m": SENSOR_WINDOW_M,
            "nozzle_m": cv.distance_in_m,
            "check_m": check_m,
            "gate_m": gate_m,
            "exit_m": gate_m + so.distance_exit_m,
            "bottle_height_m": BOTTLE_HEIGHT_M,
            "fill_setpoint_m": sim.line.setpoint_m,
            "clamp_stroke_m": p.cylinder.stroke_m,
            "eject_stroke_m": so.cylinder.stroke_m,
            "tank_height_m": p.tank.height_m,
            "tank_setpoint_m": p.tank.setpoint_m,
        },
        "commit": git_commit(),
        "recorded_utc": datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
    }


def sample(sim: Simulator) -> dict:
    line, pl = sim.line, sim.line._plant
    s: dict = {"t_s": round(sim.time_s, 6), "step": line.scans, "sim_alive": sim.sim_alive}
    s.update(_bits_and_values(sim.inputs))
    s.update(_bits_and_values(sim.applied))
    s.update(
        bottle_present=int(not line._gone),
        bottle_pos_m=round(line.bottle_position_m, _M),
        bottle_level_m=round(line.bottle_level_m, _M),
        clamp_x_m=round(float(pl.cyl_x[0]), _M),
        eject_x_m=round(float(pl.so_x[0]), _M),
        tank_level_m=round(line.tank_level_m, _M),
        spilled_m=round(pl.spilled_m, _M),
        overflow_m3=round(float(pl.tk_overflow_total[0]), 9),
        tank_dry=int(pl.tk_dry_now[0]),
        good=line.good,
        rejected=line.rejected,
        faults=sorted({f.kind.value for f in line.active_faults()}),
        link_up=int(sim.link_up),
        watchdog=int(sim.watchdog_tripped),
    )
    if line.true_readings is not None:  # only with a sensor hook (F15)
        fill, check, tank = line.true_readings
        s.update(
            level_fill_true=round(fill, _M), level_check_true=round(check, _M), level_tank_true=round(tank, _M)
        )
    ref = sim.reference
    if ref is not None and ref.pump_signal is not None:  # only with a pump signal (F17)
        asked = ref.signal_asked
        s["pump_signal"] = None if asked is None else round(asked, _M)
    s["mode"] = ref.mode.value if ref else None
    s["phase"] = int(ref.phase) if ref else None
    return s


def dumps(obj: dict) -> str:
    return json.dumps(obj, separators=(",", ":"))


def fingerprint(samples: list[dict]) -> str:
    """SHA-256 of the samples as written, header excluded."""
    h = hashlib.sha256()
    for s in samples:
        h.update(dumps(s).encode())
        h.update(b"\n")
    return h.hexdigest()


def read(path: Path) -> tuple[dict, list[dict]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    head = json.loads(lines[0])
    if head.get("format") != FORMAT:
        raise ValueError(f"{path}: not a {FORMAT} trace")
    return head, [json.loads(x) for x in lines[1:] if x]
