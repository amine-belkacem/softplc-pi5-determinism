"""The OpenPLC remote device must poll exactly the registers of docs/IO_MAP.md."""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import make_remote_device as mrd  # noqa: E402

from softplc_lab import io_map as io  # noqa: E402


def _points(dev):
    return {p["alias"]: (g["functionCode"], p["iecLocation"]) for g in dev["modbusTcpConfig"]["ioGroups"] for p in g["ioPoints"]}


def test_every_signal_at_its_io_map_address():
    dev = mrd.device("192.0.2.1", 5020)
    points = _points(dev)
    assert len(points) == len(io.SIGNALS), f"ECHEC obtenu={len(points)} attendu={len(io.SIGNALS)}"
    for s in io.SIGNALS:
        assert points[s.name][1] == s.iec, f"ECHEC {s.name} obtenu={points[s.name][1]} attendu={s.iec}"
    # hand-checked corners of the map
    for name, fc, loc in (("S1_ENTRY", "2", "%IX0.0"), ("PB_ACK", "2", "%IX1.6"), ("SIM_ALIVE", "4", "%IW3"),
                          ("LAMP_FAULT", "15", "%QX0.5"), ("PUMP_SPEED", "16", "%QW1")):
        assert points[name] == (fc, loc), f"ECHEC {name} obtenu={points[name]} attendu={(fc, loc)}"


def test_groups_start_at_zero_and_cover_the_tables():
    groups = mrd.device("192.0.2.1", 5020)["modbusTcpConfig"]["ioGroups"]
    got = [(g["functionCode"], g["offset"], g["length"]) for g in groups]
    want = [("2", "0", 15), ("4", "0", 4), ("15", "0", 6), ("16", "0", 2)]
    assert got == want, f"ECHEC obtenu={got} attendu={want}"


def test_committed_file_matches_the_generator():
    path = mrd.OUT
    dev = json.loads(path.read_text(encoding="utf-8"))
    cfg = dev["modbusTcpConfig"]
    again = mrd.device(cfg["host"], cfg["port"])
    assert dev == again, "ECHEC plc/production/devices/remote/simulator.json differe du generateur"
