"""Recording and replay of the register map (F16)."""

import os
import shutil
from pathlib import Path

import pytest

from softplc_lab import replay
from softplc_lab.simulator import Scenario

ROOT = Path(__file__).resolve().parents[1]
SCENARIO = ROOT / "scenarios" / "replay_f16.toml"


def test_columns_follow_the_register_map():
    want = ("scan", "ix", "iw0", "iw1", "iw2", "iw3", "qx", "qw0", "qw1")
    assert replay.COLUMNS == want, f"ECHEC obtenu={replay.COLUMNS} attendu={want}"


def test_write_then_read_gives_the_same_rows(tmp_path):
    rows = [replay.Row(1, 0b1, (65535, 3, 5000, 1), 0b100001, (1, 3502))]
    path = tmp_path / "r.csv"
    replay.write(path, rows, {"seed": 7})
    meta, back = replay.read(path)
    assert back == rows, f"ECHEC obtenu={back} attendu={rows}"
    assert meta["seed"] == 7 and meta["format"] == "softplc-io/1", f"ECHEC obtenu={meta}"


def test_recording_by_hand_on_the_first_seconds():
    meta, rows = replay.record(Scenario.load(SCENARIO), 2.0)
    assert len(rows) == 200, f"ECHEC obtenu={len(rows)} attendu=200"
    # PLC_ALIVE (qw0) counts the scans, SIM_ALIVE (iw3) the simulator steps: both 1, 2, 3...
    assert [r.qw[0] for r in rows[:3]] == [1, 2, 3], f"ECHEC obtenu={[r.qw[0] for r in rows[:3]]} attendu=[1, 2, 3]"
    assert [r.iw[3] for r in rows[:3]] == [1, 2, 3], f"ECHEC obtenu={[r.iw[3] for r in rows[:3]]} attendu=[1, 2, 3]"
    # Stopped until the start press at 0.5 s (step 50): every output at 0.
    assert all(r.qx == 0 for r in rows[:50]), f"ECHEC sorties avant le depart: {[r.qx for r in rows[:50]]}"
    # Healthy contacts: MOTOR_OK (bit 10), ESTOP_OK (bit 11), PB_STOP_OK (bit 13) read 1.
    healthy = (1 << 10) | (1 << 11) | (1 << 13)
    assert rows[0].ix & healthy == healthy, f"ECHEC obtenu={rows[0].ix:b} attendu bits 10, 11, 13 a 1"
    # Running a scan after the press: LAMP_RUN (bit 4) and the conveyor (bit 0).
    assert rows[60].qx & 0b10001 == 0b10001, f"ECHEC obtenu={rows[60].qx:b} attendu bits 0 et 4"


def test_compare_finds_one_changed_bit():
    rows = [replay.Row(k, 0, (0, 0, 0, k), 17, (k, 0)) for k in range(1, 11)]
    same = [(r.scan, r.qx, r.qw) for r in rows]
    c = replay.compare(rows, same)
    assert (c.wrong, c.first_wrong) == (0, None), f"ECHEC obtenu={c} attendu=0 ecart"
    changed = list(same)
    changed[6] = (7, 17 ^ 2, (7, 0))  # fill valve flipped on scan 7
    c = replay.compare(rows, changed)
    assert (c.wrong, c.first_wrong) == (1, 7), f"ECHEC obtenu={(c.wrong, c.first_wrong)} attendu=(1, 7)"


def _toolchain() -> bool:
    return bool(os.environ.get("STRUCPP") or shutil.which("strucpp")) and bool(
        shutil.which(os.environ.get("GPP", "g++"))
    )


@pytest.mark.skipif(not _toolchain(), reason="STruC++ and g++ are needed (CI plc job)")
def test_production_program_replays_the_reference(tmp_path):
    meta, rows = replay.record(Scenario.load(SCENARIO), 20.0, in_flight_m=0.0111)
    rec = tmp_path / "rec.csv"
    replay.write(rec, rows, meta)
    fb = ROOT / "plc" / "production" / "pous" / "function-blocks"
    sources = [fb / "FB_TankPI.st", fb / "FB_CycleFeatures.st", fb / "FB_ProductionLine.st",
               ROOT / "plc" / "production" / "pous" / "programs" / "ProductionMain.st"]
    exe = replay.build(sources, "ProductionMain", tmp_path / "w", os.environ.get("GPP", "g++"))
    c = replay.compare(rows, replay.run(exe, rec, tmp_path / "out.csv"))
    assert c.wrong == 0, f"ECHEC {c.wrong} scans differents, {c.detail}"
