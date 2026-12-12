"""Write the OpenPLC Editor remote device that polls the simulator.

    python tools/make_remote_device.py --host 192.168.1.20 [--port 5020]

The file is plc/production/devices/remote/simulator.json (format of OpenPLC
Editor 4.4.1, built by softplc_lab.openplc_device from io_map). The host is
the PC that runs the simulator, as the Pi sees it: it changes with the
network, so the file is rewritten for each bench (a private LAN address).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from softplc_lab.openplc_device import device  # noqa: F401  (tests use mrd.device)
from softplc_lab.simulator import DEFAULT_PORT

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "plc" / "production" / "devices" / "remote" / "simulator.json"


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
