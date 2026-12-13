"""Generate the ST test vectors that compare the ST blocks with the Python reference.

    python tools/gen_st_vectors.py          # rewrite the generated files
    python tools/gen_st_vectors.py --check  # fail if they are not up to date (CI)

FB_TankPI (F9): the tank readings the PLC really received over 20 s of a
noisy batch run with a strong pump watermark (the PI saturates at 0 there),
then a synthetic part with steps of 0.2 m up and down and a non-zero initial
command, which saturates it at 1 and at 0 and exercises the anti-windup.
The expected outputs come from plant.tank.pi_scan, scan by scan, on exactly
those inputs.

FB_CycleFeatures (F10): a run of the live simulator driven by the Python
reference sequence, with every level rounded to its Modbus count as the PLC
receives it, two emergency stops in the middle of a bottle and one stop
button. What the ST block gets on each scan (phase, transitions, levels) and
the features of each finished bottle are recorded from the reference. The ST
test chains FB_TankPI and FB_CycleFeatures, as the PLC program will.
"""

from __future__ import annotations

import argparse
import dataclasses
import sys
from pathlib import Path

import numpy as np

from softplc_lab import io_map as io
from softplc_lab.plant import LineParams, LineSpec, SortingParams, TankParams
from softplc_lab.plant import falsify, tank, watermark
from softplc_lab.plant.line import Phase, _BatchLine
from softplc_lab.simulator import Scenario, Simulator

ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "plc" / "production" / "tests"
TOL = "1.0E-6"  # F9: tolerance 1e-6 on the command


def lreal(x: float) -> str:
    """Shortest text that reads back as the same double, in ST syntax."""
    s = repr(float(x))
    if "e" in s or "E" in s:
        mant, exp = s.lower().split("e")
        if "." not in mant:
            mant += ".0"
        return f"{mant}E{int(exp)}"
    return s if "." in s else s + ".0"


def array(name: str, values: np.ndarray, per_line: int = 6) -> str:
    items = [lreal(v) for v in values]
    rows = [", ".join(items[i : i + per_line]) for i in range(0, len(items), per_line)]
    body = ",\n      ".join(rows)
    return f"    {name} : ARRAY[1..{len(items)}] OF LREAL := [\n      {body}];\n"


class _Recorder:
    """F15 hook that keeps the tank reading the PLC receives, scan by scan."""

    def __init__(self) -> None:
        self.tank: list[float] = []

    def __call__(self, view: falsify.SensorView) -> falsify.Readings:
        self.tank.append(float(view.true.level_tank[0]))
        return view.true


def run_readings(n_scans: int) -> np.ndarray:
    base = LineParams()
    nuis = dataclasses.replace(base.nuisances, recipe_change_prob=0.0)
    params = LineParams(tank=TankParams(), sorting=SortingParams(), nuisances=nuis, noisy=True)
    rec = _Recorder()
    line = _BatchLine(
        [LineSpec(seed=41_500, n_cycles=10_000)],
        params,
        sensor_hook=rec,
        pump_signal=watermark.Gaussian(0.6, seed=5),
    )
    for _ in range(n_scans):
        line.step()
    return np.array(rec.tank)


def reference(measured: np.ndarray, tp: TankParams, dt: float, init_cmd: float):
    integral = np.array([tp.ti_s * init_cmd / tp.kp_per_m])
    cmd = np.empty_like(measured)
    integ = np.empty_like(measured)
    for k, y in enumerate(measured):
        c, integral = tank.pi_scan(np.array([y]), tp.setpoint_m, integral, tp, dt)
        cmd[k], integ[k] = c[0], integral[0]
    return cmd, integ


def tank_pi_file() -> str:
    tp, dt = TankParams(), LineParams().plc.scan_s
    parts = []
    # Part 1: received readings from the plant, init_cmd as in the plant.
    y1 = run_readings(2000)
    c1, i1 = reference(y1, tp, dt, tp.initial_cmd)
    # Part 2: steps of +-0.2 m around the set point, 100 scans each, init 0.35.
    steps = np.repeat([0.3, 0.7, 0.5, 0.7, 0.3, 0.52], 100) + 0.0
    c2, i2 = reference(steps, tp, dt, 0.35)
    for name, y, c, i, init in (("plant", y1, c1, i1, tp.initial_cmd), ("steps", steps, c2, i2, 0.35)):
        sat_hi, sat_lo = int(np.sum(c == 1.0)), int(np.sum(c == 0.0))
        parts.append(
            f"TEST 'FB_TankPI equals pi_scan on {len(y)} scans ({name})'\n"
            f"  (* {sat_hi} scans saturated at 1, {sat_lo} at 0 *)\n"
            "  VAR\n"
            + array("y", y)
            + array("cmd", c)
            + array("integ", i)
            + "    k : DINT;\n    n : DINT;\n    worst_cmd : LREAL;\n    worst_int : LREAL;\n  END_VAR\n"
            "  (* STruC++ 1.0.0 ignores an ASSERT nested in FOR or IF: the loop only\n"
            "     keeps the worst gaps, and the asserts come after it. *)\n"
            f"  FOR k := 1 TO {len(y)} DO\n"
            f"    pi(measured := y[k], setpoint := {lreal(tp.setpoint_m)}, kp := {lreal(tp.kp_per_m)},\n"
            f"       ti := {lreal(tp.ti_s)}, dt := {lreal(dt)}, init_cmd := {lreal(init)});\n"
            "    worst_cmd := MAX(worst_cmd, ABS(pi.cmd - cmd[k]));\n"
            "    worst_int := MAX(worst_int, ABS(pi.integral - integ[k]));\n"
            "    n := n + 1;\n"
            "  END_FOR;\n"
            f"  ASSERT_EQ(n, {len(y)}, 'ECHEC nombre de scans compares');\n"
            f"  ASSERT_LE(worst_cmd, {TOL}, 'ECHEC commande differente de pi_scan (F9: 1e-6)');\n"
            f"  ASSERT_LE(worst_int, {TOL}, 'ECHEC integrale differente de pi_scan');\n"
            "  (* Same IEEE doubles in the same order: the gap is expected to be exactly 0. *)\n"
            "  ASSERT_EQ(worst_cmd, 0.0, 'ECHEC ecart non nul avec pi_scan');\n"
            "  ASSERT_EQ(worst_int, 0.0, 'ECHEC ecart non nul sur l integrale');\n"
            "END_TEST\n"
        )
    head = (
        "(* GENERATED by tools/gen_st_vectors.py - do not edit, run the script.\n"
        "   F9: FB_TankPI against softplc_lab.plant.tank.pi_scan on the same inputs. *)\n\n"
        "SETUP\n  VAR\n    pi : FB_TankPI;\n  END_VAR\nEND_SETUP\n\n"
    )
    return head + "\n".join(parts)


# --- FB_CycleFeatures (F10) ----------------------------------------------------

# Bottles take about 6.9 s. The emergency stop hits bottle 4 while it settles:
# it starts again from the clamp, is already full, so its fill ends on the
# first scan (f3 = 0.01 s). It hits bottle 8 while it unclamps: its settle
# statistics are lost, so f5 and f6 are not valid. The stop button at 70 s
# lets the bottle on the line finish, then the line starts again cleanly.
FEATURES_SCENARIO = """
seed = 1100
running_at_start = true

[[press]]
button = "estop"
at_s = 24.1
hold_s = 0.5
[[press]]
button = "ack"
at_s = 25.0
[[press]]
button = "start"
at_s = 25.5

[[press]]
button = "estop"
at_s = 54.0
hold_s = 0.5
[[press]]
button = "ack"
at_s = 55.0
[[press]]
button = "start"
at_s = 55.5

[[press]]
button = "stop"
at_s = 70.0
hold_s = 0.5
[[press]]
button = "start"
at_s = 80.0
"""
FEATURES_SECONDS = 95.0
FLAG_DONE, FLAG_FINISH, FLAG_RESUME = 1, 2, 4


def counts(signal: io.Analog, value: float) -> int:
    """The signed Modbus count of a level, as the PLC decodes it."""
    reg = signal.encode(value)
    return reg - 0x10000 if signal.signed and reg >= 0x8000 else reg


def run_features():
    """One reference run; returns per-scan rows and the finished bottles."""
    sim = Simulator(Scenario.from_toml(FEATURES_SCENARIO), driver="reference")
    ref = sim.reference
    rows: list[tuple[int, int, int, int]] = []  # code, level count, tank count, check
    cur = {"seq": False, "flags": 0, "phase": None}
    scan, go, finish, resume, sequence = ref.scan, ref._go, ref._finish, ref._resume, ref._sequence

    def q_scan(inp):
        c_fill = counts(io.LEVEL_FILL, inp.level_fill)
        c_check = counts(io.LEVEL_CHECK, inp.level_check)
        c_tank = counts(io.LEVEL_TANK, inp.level_tank)
        q = dataclasses.replace(
            inp,
            level_fill=io.LEVEL_FILL.decode(c_fill & 0xFFFF),
            level_check=io.LEVEL_CHECK.decode(c_check & 0xFFFF),
            level_tank=io.LEVEL_TANK.decode(c_tank),
        )
        cur["flags"], cur["phase"] = 0, None
        out = scan(q)
        if cur["phase"] is not None:  # the line ran on this scan
            ph = cur["phase"]
            # Only the level the block reads in this phase is kept: the file
            # stays small and the block must not read the other one.
            lvl = c_fill if ph in (Phase.FILL, Phase.SETTLE) else c_check if ph == Phase.CHECK else 0
            rows.append((ph * 8 + cur["flags"], lvl, c_tank))
        return out

    def q_go(phase):
        if cur["seq"]:
            cur["flags"] |= FLAG_DONE
        go(phase)

    def q_finish():
        cur["flags"] |= FLAG_FINISH
        finish()

    def q_resume():
        if not (ref.phase == Phase.TRANSFER_IN and ref._scans == 0):
            cur["flags"] |= FLAG_RESUME
        resume()

    def q_sequence(inp):
        cur["phase"], cur["seq"] = ref.phase, True
        try:
            sequence(inp)
        finally:
            cur["seq"] = False

    ref.scan, ref._go, ref._finish, ref._resume, ref._sequence = (
        q_scan, q_go, q_finish, q_resume, q_sequence
    )
    for _ in range(round(FEATURES_SECONDS / sim.dt)):
        sim.tick()
    return rows, ref.bottles, ref.setpoint_m, sim.scenario.params()


def int_array(name: str, values, per_line: int = 16) -> str:
    items = [str(int(v)) for v in values]
    rows = [", ".join(items[i : i + per_line]) for i in range(0, len(items), per_line)]
    body = ",\n      ".join(rows)
    return f"    {name} : ARRAY[1..{len(items)}] OF DINT := [\n      {body}];\n"


def bool_array(name: str, values) -> str:
    items = ["TRUE" if v else "FALSE" for v in values]
    rows = [", ".join(items[i : i + 10]) for i in range(0, len(items), 10)]
    body = ",\n      ".join(rows)
    return f"    {name} : ARRAY[1..{len(items)}] OF BOOL := [\n      {body}];\n"


def cycle_features_file() -> str:
    rows, bottles, sp, params = run_features()
    tp, pl = params.tank, params.plc
    nb, ns = len(bottles), len(rows)
    codes, lvls, tanks = (np.array([r[i] for r in rows]) for i in range(3))
    resumes = int(np.sum(codes & FLAG_RESUME > 0))
    interrupted = sum(b.interrupted for b in bottles)
    if resumes < 2 or interrupted < 2 or interrupted == nb:
        raise RuntimeError(f"scenario no longer covers the stops: {resumes} resumes, {interrupted} interrupted")

    def col(name):
        return np.array([getattr(b, name) for b in bottles], dtype=float)

    f4 = col("f4_slope_m_s")
    f5, f6 = col("f5_sensor_gap_m"), col("f6_level_std_m")
    f4_ok, st_ok = ~np.isnan(f4), ~np.isnan(f5)
    feats = {
        "e_f1": col("f1_transfer_s"),
        "e_f2": col("f2_stroke_s"),
        "e_f3": col("f3_fill_s"),
        "e_f4": np.where(f4_ok, f4, 0.0),
        "e_f5": np.where(st_ok, f5, 0.0),
        "e_f6": np.where(st_ok, f6, 0.0),
        "e_t1": col("t1_tank_level_m"),
        "e_t2": col("t2_pump_cmd"),
        "e_ck": col("s1_check_level_m"),
    }
    gap_lines = "".join(
        f"        worst := MAX(worst, ABS(fc.{out} - {name}[b]));\n"
        for name, out in (
            ("e_f1", "f1_transfer_s"), ("e_f2", "f2_stroke_s"), ("e_f3", "f3_fill_s"),
            ("e_t1", "t1_tank_level_m"), ("e_t2", "t2_pump_cmd"), ("e_ck", "check_level_m"),
        )
    )
    head = (
        "(* GENERATED by tools/gen_st_vectors.py - do not edit, run the script.\n"
        "   F10: FB_CycleFeatures against softplc_lab.sequence.ReferenceSequence on a\n"
        f"   recorded run: {ns} scans of the running line, {nb} bottles, {interrupted} of them\n"
        "   interrupted by an emergency stop. Levels are the Modbus counts the PLC\n"
        "   receives (0.01 mm for the bottles, 0.1 mm for the tank). The pump command\n"
        "   comes from FB_TankPI on the same tank readings, as in the PLC program.\n"
        "   code = phase * 8 + 1 (phase ends) + 2 (bottle out) + 4 (restart after a stop).\n"
        "   lvl = fill level count in FILL and SETTLE, check level count in CHECK, else 0. *)\n\n"
        "SETUP\n  VAR\n    pi : FB_TankPI;\n    fc : FB_CycleFeatures;\n  END_VAR\nEND_SETUP\n\n"
    )
    body = (
        f"TEST 'FB_CycleFeatures equals the reference on {nb} bottles ({ns} scans)'\n"
        "  VAR\n"
        + int_array("code", codes)
        + int_array("lvl", lvls)
        + int_array("tank", tanks)
        + "".join(array(k, v) for k, v in feats.items())
        + bool_array("e_f4_ok", f4_ok)
        + bool_array("e_st_ok", st_ok)
        + bool_array("e_int", [b.interrupted for b in bottles])
        + "    k : DINT;\n    b : DINT;\n    level : LREAL;\n    worst : LREAL;\n"
        "    worst_f4 : LREAL;\n    worst_f56 : LREAL;\n    bad_flags : DINT;\n    extra : DINT;\n"
        "  END_VAR\n"
        "  (* STruC++ 1.0.0 ignores an ASSERT nested in FOR or IF: the loop only\n"
        "     keeps the worst gaps and counts, the asserts come after it. *)\n"
        f"  FOR k := 1 TO {ns} DO\n"
        f"    pi(measured := DINT_TO_LREAL(tank[k]) * {lreal(io.LEVEL_TANK.per_count)}, setpoint := {lreal(tp.setpoint_m)},\n"
        f"       kp := {lreal(tp.kp_per_m)}, ti := {lreal(tp.ti_s)}, dt := {lreal(pl.scan_s)}, init_cmd := 0.0);\n"
        f"    level := DINT_TO_LREAL(lvl[k]) * {lreal(io.LEVEL_FILL.per_count)};\n"
        "    fc(phase := DINT_TO_INT(code[k] / 8), done := (code[k] MOD 2) = 1,\n"
        "       finish := ((code[k] / 2) MOD 2) = 1, resume := ((code[k] / 4) MOD 2) = 1,\n"
        "       level_fill := level, level_check := level,\n"
        f"       level_tank := DINT_TO_LREAL(tank[k]) * {lreal(io.LEVEL_TANK.per_count)}, pump := pi.cmd,\n"
        f"       setpoint := {lreal(sp)}, dt := {lreal(pl.scan_s)},\n"
        f"       slope_skip_scans := {pl.slope_skip_scans}, settle_sample_from := {pl.settle_sample_from});\n"
        "    IF fc.ready THEN\n"
        "      b := b + 1;\n"
        f"      IF b <= {nb} THEN\n"
        + gap_lines
        + "        IF e_f4_ok[b] THEN\n"
        "          worst_f4 := MAX(worst_f4, ABS(fc.f4_slope_m_s - e_f4[b]));\n"
        "        END_IF;\n"
        "        IF e_st_ok[b] THEN\n"
        "          worst_f56 := MAX(worst_f56, ABS(fc.f5_sensor_gap_m - e_f5[b]));\n"
        "          worst_f56 := MAX(worst_f56, ABS(fc.f6_level_std_m - e_f6[b]));\n"
        "        END_IF;\n"
        "        IF (fc.f4_valid <> e_f4_ok[b]) OR (fc.settle_valid <> e_st_ok[b])\n"
        "           OR (fc.interrupted <> e_int[b]) THEN\n"
        "          bad_flags := bad_flags + 1;\n"
        "        END_IF;\n"
        "      ELSE\n"
        "        extra := extra + 1;\n"
        "      END_IF;\n"
        "    END_IF;\n"
        "  END_FOR;\n"
        f"  ASSERT_EQ(b, {nb}, 'ECHEC nombre de bouteilles terminees');\n"
        "  ASSERT_EQ(extra, 0, 'ECHEC bouteilles en trop');\n"
        "  ASSERT_EQ(bad_flags, 0, 'ECHEC drapeaux f4_valid, settle_valid ou interrupted differents');\n"
        f"  ASSERT_LE(worst, {TOL}, 'ECHEC f1 f2 f3 t1 t2 ou niveau controle differents de la reference');\n"
        f"  ASSERT_LE(worst_f4, {TOL}, 'ECHEC pente f4 differente de la reference');\n"
        f"  ASSERT_LE(worst_f56, {TOL}, 'ECHEC f5 ou f6 differents de la reference');\n"
        "  (* Same IEEE doubles in the same order: the gaps are expected to be exactly 0. *)\n"
        "  ASSERT_EQ(worst, 0.0, 'ECHEC ecart non nul sur f1 f2 f3 t1 t2');\n"
        "  ASSERT_EQ(worst_f4, 0.0, 'ECHEC ecart non nul sur f4');\n"
        "  ASSERT_EQ(worst_f56, 0.0, 'ECHEC ecart non nul sur f5 f6');\n"
        "END_TEST\n"
    )
    return head + body


# --- FB_ProductionLine (J2 production program) ----------------------------------


@dataclasses.dataclass(frozen=True)
class BenchScenario(Scenario):
    """A scenario with the share of foaming bottles, which TOML does not carry."""

    foam_prob: float = 0.0  # share of under-filled bottles (sorting)

    def params(self) -> LineParams:
        p = super().params()
        return dataclasses.replace(p, sorting=dataclasses.replace(p.sorting, foam_prob=self.foam_prob))


# Production: the operator starts the line, a third of the bottles foam (so
# some are rejected), the stop button lets the bottle finish, start again.
LINE_RUN = """
seed = 1204
[[press]]
button = "start"
at_s = 0.5
[[press]]
button = "stop"
at_s = 33.0
hold_s = 0.5
[[press]]
button = "start"
at_s = 40.0
"""
# Faults: emergency stop in the middle of a bottle, thermal trip, then a
# jammed clamp that blocks its step until its alarm (CLAMP_JAM, 1.5 s). Each
# one is acknowledged and the line started again.
LINE_FAULTS = """
seed = 1201
[[press]]
button = "start"
at_s = 0.5
[[press]]
button = "estop"
at_s = 9.0
hold_s = 0.5
[[press]]
button = "ack"
at_s = 10.5
[[press]]
button = "start"
at_s = 11.0
[[fault]]
kind = "motor_trip"
start_s = 17.0
end_s = 19.0
[[press]]
button = "ack"
at_s = 20.0
[[press]]
button = "start"
at_s = 20.5
[[fault]]
kind = "clamp_jam"
start_s = 27.0
end_s = 32.0
[[press]]
button = "ack"
at_s = 33.0
[[press]]
button = "start"
at_s = 33.5
"""
LINE_CASES = (
    ("production with rejects and a stop", LINE_RUN, 50.0, {"foam_prob": 0.3}),
    ("stops and faults", LINE_FAULTS, 42.0, {}),
)
IN_BITS = tuple(sig.name.lower() for sig in io.signals_in(io.Table.INPUT_BIT))
OUT_BITS = tuple(sig.name.lower() for sig in io.signals_in(io.Table.OUTPUT_BIT))


def run_line(text: str, seconds: float, extra: dict):
    """Reference run seen from the PLC's registers: inputs and outputs per scan."""
    scenario = dataclasses.replace(BenchScenario.from_toml(text), **extra)
    sim = Simulator(scenario, driver="reference")
    ref = sim.reference
    scan = ref.scan
    rows = []

    def q_scan(inp):
        c_fill = counts(io.LEVEL_FILL, inp.level_fill)
        c_check = counts(io.LEVEL_CHECK, inp.level_check)
        c_tank = counts(io.LEVEL_TANK, inp.level_tank)
        q = dataclasses.replace(
            inp,
            level_fill=io.LEVEL_FILL.decode(c_fill & 0xFFFF),
            level_check=io.LEVEL_CHECK.decode(c_check & 0xFFFF),
            level_tank=io.LEVEL_TANK.decode(c_tank),
        )
        out = scan(q)
        bits_in = sum(1 << i for i, name in enumerate(IN_BITS) if getattr(q, name))
        bits_out = sum(1 << i for i, name in enumerate(OUT_BITS) if getattr(out, name))
        pump = io.PUMP_SPEED.encode(out.pump_speed)
        # SIM_ALIVE above the 15 input bits: 31 bits, still a positive DINT.
        packed_in = bits_in + (q.sim_alive << len(IN_BITS))
        rows.append((packed_in, c_fill, c_check, c_tank, bits_out + 64 * pump, ref.mode.name, out.alarms,
                     int(ref.active), int(ref.unacked)))
        return out

    ref.scan = q_scan
    for _ in range(round(seconds / sim.dt)):
        sim.tick()
    params = scenario.params()
    good = sum(not b.s2_rejected for b in ref.bottles)
    return rows, len(ref.bottles) - good, good, ref.setpoint_m, params


def production_line_file() -> str:
    parts = []
    for name, text, seconds, extra in LINE_CASES:
        rows, rejected, good, sp, params = run_line(text, seconds, extra)
        ns = len(rows)
        modes = [r[5] for r in rows]
        pl, so, tp = params.plc, params.sorting, params.tank
        seen = sorted(set(modes))
        if name.startswith("production") and (rejected == 0 or "STOPPING" not in seen):
            raise RuntimeError(f"{name}: no reject or no stop ({rejected}, {seen})")
        if name.startswith("stops") and modes.count("FAULT") == 0:
            raise RuntimeError(f"{name}: no fault")
        in_names = ", ".join(f"{i} {n.upper()}" for i, n in enumerate(IN_BITS))
        out_names = ", ".join(f"{i} {n.upper()}" for i, n in enumerate(OUT_BITS))
        calls = "".join(
            f"       {n} := ((inp[k] / {1 << i}) MOD 2) = 1,\n" for i, n in enumerate(IN_BITS)
        )
        outs = " + ".join(
            f"BOOL_TO_DINT(line.{n}) * {1 << i}" for i, n in enumerate(OUT_BITS)
        )
        mode_counts = ", ".join(f"{m} {modes.count(m)}" for m in ("STOPPED", "RUNNING", "STOPPING", "FAULT"))
        parts.append(
            f"TEST 'FB_ProductionLine equals the reference sequence: {name} ({ns} scans)'\n"
            f"  (* scans per mode: {mode_counts}; bottles: {good} good, {rejected} rejected *)\n"
            "  VAR\n"
            + int_array("inp", [r[0] for r in rows])
            + int_array("fill", [r[1] for r in rows])
            + int_array("check", [r[2] for r in rows])
            + int_array("tank", [r[3] for r in rows])
            + int_array("expected", [r[4] for r in rows])
            + int_array("alarm", [r[6] for r in rows])
            + int_array("active", [r[7] for r in rows])
            + int_array("unacked", [r[8] for r in rows])
            + "    k : DINT;\n    got : DINT;\n    n : DINT;\n    wrong : DINT;\n    first_wrong : DINT;\n"
            "  END_VAR\n"
            "  (* No ASSERT inside the loop: STruC++ 1.0.0 would ignore it. *)\n"
            f"  FOR k := 1 TO {ns} DO\n"
            "    line(\n"
            + calls
            + "       level_fill_raw := DINT_TO_INT(fill[k]), level_check_raw := DINT_TO_INT(check[k]),\n"
            "       level_tank_raw := DINT_TO_UINT(tank[k]),\n"
            f"       sim_alive_raw := DINT_TO_UINT(inp[k] / {1 << len(IN_BITS)}),\n"
            f"       setpoint := {lreal(sp)}, in_flight_m := {lreal(so.in_flight_m)},\n"
            f"       tolerance_m := {lreal(so.tolerance_m)}, tank_setpoint := {lreal(tp.setpoint_m)},\n"
            f"       settle_scans := {pl.settle_scans}, check_scans := {pl.check_scans},\n"
            f"       scan_s := {lreal(pl.scan_s)});\n"
            f"    got := {outs} + UINT_TO_DINT(line.pump_raw) * 64;\n"
            "    IF (got <> expected[k]) OR (WORD_TO_DINT(line.alarms) <> alarm[k])\n"
            "       OR (WORD_TO_DINT(line.alarms_active) <> active[k])\n"
            "       OR (WORD_TO_DINT(line.alarms_unacked) <> unacked[k]) THEN\n"
            "      wrong := wrong + 1;\n"
            "      IF first_wrong = 0 THEN\n"
            "        first_wrong := k;\n"
            "      END_IF;\n"
            "    END_IF;\n"
            "    n := n + 1;\n"
            "  END_FOR;\n"
            f"  ASSERT_EQ(n, {ns}, 'ECHEC nombre de scans compares');\n"
            "  ASSERT_EQ(first_wrong, 0, 'ECHEC premier scan ou les sorties different de la reference');\n"
            "  ASSERT_EQ(wrong, 0, 'ECHEC scans dont les sorties different de la reference');\n"
            f"  ASSERT_EQ(line.good, {good}, 'ECHEC bouteilles bonnes');\n"
            f"  ASSERT_EQ(line.rejected, {rejected}, 'ECHEC bouteilles rejetees');\n"
            "END_TEST\n"
        )
    head = (
        "(* GENERATED by tools/gen_st_vectors.py - do not edit, run the script.\n"
        "   J2-J3: FB_ProductionLine against softplc_lab.sequence.ReferenceSequence,\n"
        "   scan by scan, on runs of the live simulator seen through the Modbus registers.\n"
        f"   inp: input bits, bit i = {in_names};\n"
        f"   SIM_ALIVE = inp / {1 << len(IN_BITS)}.\n"
        "   fill, check, tank: the three input registers (signed counts for the bottles).\n"
        f"   expected: output bits ({out_names}) + 64 * PUMP_SPEED register;\n"
        "   alarm: the ALARMS register; active, unacked: the ISA-18.2 words (J4). *)\n\n"
        "SETUP\n  VAR\n    line : FB_ProductionLine;\n  END_VAR\nEND_SETUP\n\n"
    )
    return head + "\n".join(parts)


FILES = {
    TESTS / "test_tank_pi_vectors.st": tank_pi_file,
    TESTS / "test_cycle_features_vectors.st": cycle_features_file,
    TESTS / "test_production_line_vectors.st": production_line_file,
}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if a generated file is out of date")
    args = ap.parse_args()
    stale = []
    for path, make in FILES.items():
        text = make()
        if args.check:
            if not path.exists() or path.read_text(encoding="utf-8") != text:
                stale.append(path)
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8", newline="\n")
            print(f"wrote {path.relative_to(ROOT)}")
    if stale:
        for p in stale:
            print(f"ECHEC {p.relative_to(ROOT)} n'est pas a jour: relancer tools/gen_st_vectors.py")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
