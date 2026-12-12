"""Write the OpenPLC Editor remote device that polls the simulator.

    python tools/make_remote_device.py --host 192.168.1.20 [--port 5020]

The file is plc/production/devices/remote/simulator.json, in the format of
OpenPLC Editor 4.4.1 (PLCRemoteDevice, protocol modbus-tcp). One I/O group per
Modbus table, built from softplc_lab.io_map so the PLC side cannot drift from
docs/IO_MAP.md: the editor maps a group onto consecutive IEC addresses from
its first point, and the first free addresses of a fresh project are exactly
%IX0.0, %IW0, %QX0.0 and %QW0.

The host is the PC that runs the simulator, as the Pi sees it: it changes with
the network, so the file is rewritten for each bench and the address is not a
secret (a private LAN address).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from softplc_lab import io_map as io
from softplc_lab.simulator import DEFAULT_PORT

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "plc" / "production" / "devices" / "remote" / "simulator.json"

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


def device(host: str, port: int) -> dict:
    groups = []
    for table, fc, kind, prefix, bit in GROUPS:
        signals = list(io.signals_in(table))
        addresses = [s.address for s in signals]
        if addresses != list(range(len(signals))):
            raise ValueError(f"{table}: addresses are not 0..n-1, one group cannot cover them")
        name = table.name.lower()
        groups.append(
            {
                "id": name,
                "name": name,
                "functionCode": fc,
                "cycleTime": POLL_MS,
                "offset": "0",
                "length": len(signals),
                # J2 keeps the runtime's historical behaviour; what the PLC
                # does when the link drops is decided with the watchdogs (J3).
                "errorHandling": "keep-last-value",
                "ioPoints": [
                    {
                        "id": f"{name}_{s.address}",
                        "name": f"{name}_{s.address}",
                        "type": kind,
                        "iecLocation": iec(prefix, bit, s.address),
                        "alias": s.name,
                    }
                    for s in signals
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


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", required=True, help="the PC running softplc-sim, as the Pi reaches it")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = ap.parse_args(argv)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(device(args.host, args.port), indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"wrote {OUT.relative_to(ROOT)} (simulator at {args.host}:{args.port})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
