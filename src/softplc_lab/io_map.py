"""I/O map between the simulated line and the PLC. Single source of truth.

The simulator, the PLC program, the measurement scripts and the attack proxy
of ics-stealthy-attack-bench all read their addresses here. docs/IO_MAP.md is
generated from this file:

    python -m softplc_lab.io_map --write docs/IO_MAP.md

Append only: an address already given never changes meaning (docs/SPEC.md,
section 9). tests/test_io_map.py holds a frozen copy and fails otherwise.
"""

from __future__ import annotations

import argparse
import math
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

BITS_PER_BYTE = 8
BITS_PER_REGISTER = 16


class Table(Enum):
    """Modbus table, with the function code the PLC uses and the IEC area it lands in."""

    INPUT_BIT = ("discrete input", 2, "%IX")
    INPUT_WORD = ("input register", 4, "%IW")
    OUTPUT_BIT = ("coil", 15, "%QX")
    OUTPUT_WORD = ("holding register", 16, "%QW")

    def __init__(self, label: str, function_code: int, iec_area: str):
        self.label = label
        self.function_code = function_code
        self.iec_area = iec_area

    @property
    def is_bit(self) -> bool:
        return self in (Table.INPUT_BIT, Table.OUTPUT_BIT)


@dataclass(frozen=True)
class Signal:
    name: str
    table: Table
    address: int
    meaning: str

    @property
    def iec(self) -> str:
        if self.table.is_bit:
            return f"{self.table.iec_area}{self.address // BITS_PER_BYTE}.{self.address % BITS_PER_BYTE}"
        return f"{self.table.iec_area}{self.address}"


@dataclass(frozen=True)
class Analog(Signal):
    """A physical value carried as an integer count in one 16-bit register."""

    unit: str
    per_count: float  # physical value of one count
    low: int  # lowest and highest count the transmitter can send
    high: int
    signed: bool = False

    def encode(self, value: float) -> int:
        """Physical value to register. Out of range saturates, like a real transmitter."""
        if not math.isfinite(value):
            raise ValueError(f"{self.name}: cannot encode {value}")
        count = min(max(round(value / self.per_count), self.low), self.high)
        return count & 0xFFFF  # two's complement for signed signals

    def decode(self, register: int) -> float:
        if not 0 <= register <= 0xFFFF:
            raise ValueError(f"{self.name}: {register} is not a 16-bit register")
        if self.signed and register >= 0x8000:
            register -= 0x10000
        return register * self.per_count


_DI, _IR, _CO, _HR = Table.INPUT_BIT, Table.INPUT_WORD, Table.OUTPUT_BIT, Table.OUTPUT_WORD

# Process -> PLC, bits. The "_OK" contacts are wired normally closed: 1 means
# healthy, so a cut wire reads as a fault and stops the line.
S1_ENTRY = Signal("S1_ENTRY", _DI, 0, "bottle at the entry")
S2_FILL = Signal("S2_FILL", _DI, 1, "bottle in place under the nozzle")
S3_CHECK = Signal("S3_CHECK", _DI, 2, "bottle at the check station")
S4_GATE = Signal("S4_GATE", _DI, 3, "bottle at the sorting gate")
S5_GOOD = Signal("S5_GOOD", _DI, 4, "bottle at the good exit")
S6_REJECT = Signal("S6_REJECT", _DI, 5, "bottle falling into the reject bin")
CLAMP_EXTENDED = Signal("CLAMP_EXTENDED", _DI, 6, "clamp cylinder, extended end switch")
CLAMP_RETRACTED = Signal("CLAMP_RETRACTED", _DI, 7, "clamp cylinder, retracted end switch")
EJECT_EXTENDED = Signal("EJECT_EXTENDED", _DI, 8, "reject cylinder, extended end switch")
EJECT_RETRACTED = Signal("EJECT_RETRACTED", _DI, 9, "reject cylinder, retracted end switch")
MOTOR_OK = Signal("MOTOR_OK", _DI, 10, "conveyor thermal relay, normally closed (0 = tripped)")
ESTOP_OK = Signal("ESTOP_OK", _DI, 11, "emergency stop, normally closed (0 = pressed)")
PB_START = Signal("PB_START", _DI, 12, "start button (1 = pressed)")
PB_STOP_OK = Signal("PB_STOP_OK", _DI, 13, "stop button, normally closed (0 = pressed)")
PB_ACK = Signal("PB_ACK", _DI, 14, "fault acknowledge button (1 = pressed)")

# Process -> PLC, registers. Bottle levels are signed: around an empty bottle
# the sensor noise goes below zero, and cutting it would bias the average.
LEVEL_FILL = Analog("LEVEL_FILL", _IR, 0, "filling-station level", "m", 1e-5, -32768, 32767, True)
LEVEL_CHECK = Analog("LEVEL_CHECK", _IR, 1, "check-station level", "m", 1e-5, -32768, 32767, True)
LEVEL_TANK = Analog("LEVEL_TANK", _IR, 2, "buffer tank level", "m", 1e-4, 0, 10000)
SIM_ALIVE = Signal("SIM_ALIVE", _IR, 3, "simulator life counter, +1 per 10 ms step, 65535 -> 0")

# PLC -> process, bits. All at 0 is the safe state.
CONVEYOR_RUN = Signal("CONVEYOR_RUN", _CO, 0, "conveyor M1 on")
FILL_VALVE = Signal("FILL_VALVE", _CO, 1, "filling valve Y1 open")
CLAMP_EXTEND = Signal("CLAMP_EXTEND", _CO, 2, "clamp cylinder V2: 1 extend, 0 retract")
EJECT_EXTEND = Signal("EJECT_EXTEND", _CO, 3, "reject cylinder V1: 1 extend, 0 retract")
LAMP_RUN = Signal("LAMP_RUN", _CO, 4, "green lamp, line running")
LAMP_FAULT = Signal("LAMP_FAULT", _CO, 5, "red lamp, fault present")

# PLC -> process, registers. The life counter sits at %QW0 like in the J0
# heartbeat program, so the J0 probe can tell a running PLC in both cases.
PLC_ALIVE = Signal("PLC_ALIVE", _HR, 0, "PLC life counter, +1 per scan, 65535 -> 0")
PUMP_SPEED = Analog("PUMP_SPEED", _HR, 1, "buffer tank pump speed command", "-", 1e-4, 0, 10000)
# Added at J3: one bit per alarm, latched until acknowledged (list in docs/PROCESS.md).
ALARMS = Signal("ALARMS", _HR, 2, "alarm bits, latched until acknowledged (J3)")

SIGNALS: tuple[Signal, ...] = (
    S1_ENTRY, S2_FILL, S3_CHECK, S4_GATE, S5_GOOD, S6_REJECT,
    CLAMP_EXTENDED, CLAMP_RETRACTED, EJECT_EXTENDED, EJECT_RETRACTED,
    MOTOR_OK, ESTOP_OK, PB_START, PB_STOP_OK, PB_ACK,
    LEVEL_FILL, LEVEL_CHECK, LEVEL_TANK, SIM_ALIVE,
    CONVEYOR_RUN, FILL_VALVE, CLAMP_EXTEND, EJECT_EXTEND, LAMP_RUN, LAMP_FAULT,
    PLC_ALIVE, PUMP_SPEED, ALARMS,
)  # fmt: skip

# Seeds, first and last included. A run outside its range could silently reuse
# data another project trained or calibrated on.
SEED_RANGES: tuple[tuple[str, int, int], ...] = (
    ("softplc-pi5-determinism, scenarios and campaigns", 1_000, 9_999),
    ("plc-drift-twin, set A", 10_000, 19_999),
    ("plc-drift-twin, set B", 20_000, 29_999),
    ("plc-drift-twin, set C (39996 to 39999: demo figure)", 30_000, 39_999),
    ("ics-stealthy-attack-bench", 40_000, 49_999),
    ("LLM-written PLC code project", 50_000, 59_999),
)


def signals_in(table: Table) -> Iterator[Signal]:
    return (s for s in SIGNALS if s.table is table)


def _signal_rows(table: Table) -> list[str]:
    rows = []
    for s in signals_in(table):
        if isinstance(s, Analog):
            kind = "INT" if s.signed else "UINT"
            unit = f"{s.per_count:g} {s.unit}" if s.unit != "-" else f"{s.per_count:g} (0 to 1)"
            extra = f"{kind}, 1 count = {unit}, {s.low} to {s.high}"
        else:
            extra = "BOOL" if table.is_bit else "UINT"
        rows.append(f"| {s.address} | `{s.iec}` | `{s.name}` | {extra} | {s.meaning} |")
    return rows


def to_markdown() -> str:
    lines = [
        "# I/O map",
        "",
        "<!-- Generated by `python -m softplc_lab.io_map --write docs/IO_MAP.md`. Do not edit. -->",
        "",
        "The simulator is the Modbus TCP server (the remote I/O), the PLC is the client",
        "that polls it. Addresses are the ones on the wire, starting at 0.",
        "",
        "Rule: append only. An address already given never changes meaning.",
    ]
    titles = {
        Table.INPUT_BIT: "Process to PLC: bits",
        Table.INPUT_WORD: "Process to PLC: registers",
        Table.OUTPUT_BIT: "PLC to process: bits",
        Table.OUTPUT_WORD: "PLC to process: registers",
    }
    for table, title in titles.items():
        lines += [
            "",
            f"## {title}",
            "",
            f"Modbus table: {table.label}, function code {table.function_code}.",
            "",
            "| Address | PLC | Name | Type | Meaning |",
            "|---|---|---|---|---|",
            *_signal_rows(table),
        ]
    lines += [
        "",
        "## Why it is wired this way",
        "",
        "- **Life counters in both directions.** When the link drops, the OpenPLC",
        "  v4.4.1 Modbus client keeps the last value it read by default. Frozen inputs",
        "  look healthy, so the PLC can only notice through `SIM_ALIVE` standing still.",
        "  The simulator watches `PLC_ALIVE` for the same reason.",
        "- **Safety contacts are normally closed** (`ESTOP_OK`, `MOTOR_OK`,",
        "  `PB_STOP_OK`): a cut wire reads as a fault, not as \"all good\".",
        "- **All outputs at 0 is the safe state**: conveyor off, valve closed, both",
        "  cylinders retracted, pump stopped.",
        "- **Bottle levels use 0.01 mm counts.** The sensor noise is 0.5 mm, so the",
        "  rounding (0.003 mm rms) stays far below it and does not disturb the features.",
        "",
        "Values that live inside the PLC (tank set point, alarms, per-bottle features)",
        "are not on this map: they are read on the PLC side and will be listed with the",
        "PLC program at J2.",
        "",
        "## Seed ranges",
        "",
        "| Used by | First | Last |",
        "|---|---|---|",
        *(f"| {who} | {first} | {last} |" for who, first, last in SEED_RANGES),
        "",
    ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Print or write the I/O map document.")
    parser.add_argument("--write", type=Path, metavar="FILE", help="write to FILE instead of stdout")
    args = parser.parse_args(argv)
    if args.write:
        args.write.write_text(to_markdown(), encoding="utf-8", newline="\n")
    else:
        sys.stdout.write(to_markdown())
    return 0


if __name__ == "__main__":
    sys.exit(main())
