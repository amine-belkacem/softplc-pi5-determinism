"""OpenPLC Editor 4.4.1 remote device (Modbus master) that polls the simulator.

One I/O group per Modbus table, built from io_map so the PLC side cannot
drift from docs/IO_MAP.md: the editor maps a group onto consecutive IEC
addresses from its first point, and the first free addresses of a fresh
project are exactly %IX0.0, %IW0, %QX0.0 and %QW0.
"""

from __future__ import annotations

from . import io_map as io

POLL_MS = 10  # one poll per PLC scan
TIMEOUT_MS = 100

# function code, editor point type, IEC prefix, bit addressed
GROUPS = (
    (io.Table.INPUT_BIT, "2", "Digital Input (Discrete Input)", "%IX", True),
    (io.Table.INPUT_WORD, "4", "Analog Input (Input Register)", "%IW", False),
    (io.Table.OUTPUT_BIT, "15", "Digital Output (Multiple Coils)", "%QX", True),
    (io.Table.OUTPUT_WORD, "16", "Analog Output (Multiple Registers)", "%QW", False),
)


def iec(prefix: str, bit: bool, address: int) -> str:
    return f"{prefix}{address // 8}.{address % 8}" if bit else f"{prefix}{address}"


def device(host: str, port: int, extra_words: tuple[str, ...] = ()) -> dict:
    """The remote device; ``extra_words`` appends replay-only registers (\"step\", \"ack\")."""
    groups = []
    for table, fc, kind, prefix, bit in GROUPS:
        signals = list(io.signals_in(table))
        addresses = [s.address for s in signals]
        if addresses != list(range(len(signals))):
            raise ValueError(f"{table}: addresses are not 0..n-1, one group cannot cover them")
        names = [(s.address, s.name) for s in signals]
        if table is io.Table.INPUT_WORD and "step" in extra_words:
            names.append((len(names), "REPLAY_STEP"))
        if table is io.Table.OUTPUT_WORD and "ack" in extra_words:
            names.append((len(names), "REPLAY_ACK"))
        name = table.name.lower()
        groups.append(
            {
                "id": name,
                "name": name,
                "functionCode": fc,
                "cycleTime": POLL_MS,
                "offset": "0",
                "length": len(names),
                # J2 keeps the runtime's historical behaviour; what the PLC
                # does when the link drops is decided with the watchdogs (J3).
                "errorHandling": "keep-last-value",
                "ioPoints": [
                    {
                        "id": f"{name}_{a}",
                        "name": f"{name}_{a}",
                        "type": kind,
                        "iecLocation": iec(prefix, bit, a),
                        "alias": alias,
                    }
                    for a, alias in names
                ],
            }
        )
    return {
        "name": "simulator",
        "protocol": "modbus-tcp",
        "modbusTcpConfig": {
            "transport": "tcp",
            "host": host,
            "port": port,
            "reconnect": True,
            "timeout": TIMEOUT_MS,
            "slaveId": 1,
            "ioGroups": groups,
        },
    }
