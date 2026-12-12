"""Generate the ST test vectors that compare the ST blocks with the Python reference.

    python tools/gen_st_vectors.py          # rewrite the generated files
    python tools/gen_st_vectors.py --check  # fail if they are not up to date (CI)

FB_TankPI (F9): the tank readings the PLC really received over 20 s of a
noisy batch run with a strong pump watermark (the PI saturates at 0 there),
then a synthetic part with steps of 0.2 m up and down and a non-zero initial
command, which saturates it at 1 and at 0 and exercises the anti-windup. The expected outputs come from plant.tank.pi_scan, scan by
scan, on exactly those inputs.
"""

from __future__ import annotations

import argparse
import dataclasses
import sys
from pathlib import Path

import numpy as np

from softplc_lab.plant import LineParams, LineSpec, SortingParams, TankParams
from softplc_lab.plant import falsify, tank, watermark
from softplc_lab.plant.line import _BatchLine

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


FILES = {TESTS / "test_tank_pi_vectors.st": tank_pi_file}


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
