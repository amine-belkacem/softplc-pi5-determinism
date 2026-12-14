"""The FUXA project of the bench (J4): connection, tags, alarms, history.

    softplc-fuxa-project --address opc.tcp://172.23.213.105:4840/openplc/opcua --out fuxa/project.json
    softplc-fuxa-project --address ... --load http://127.0.0.1:1881   (asks for the operator password)

One OPC UA device (the PLC), one tag per node of the PLC's OPC UA server
(softplc_lab.opcua_server, same 51 node ids), one FUXA alarm per bit of the
ALARMS register (bitmask), history (DAQ) on the values worth a trend. The
screens are drawn in FUXA's editor and kept in the same file (``views``
argument, taken from an export of FUXA).

The PLC holds the alarm logic and its ISA-18.2 states; FUXA shows the ALARMS
bits in its alarm list and keeps their history (ack mode "float": FUXA does
not ask for its own acknowledgement, the operator acknowledges the PLC with
the scada_ack button). The connection password is never in the file: FUXA
keeps it in its own database, set with ``--load``.
"""

from __future__ import annotations

import argparse
import getpass
import json
import os
import sys
import urllib.request
from pathlib import Path

from . import opcua_server as ou
from .sequence import Alarm, TRIP

DEVICE_ID = "plc-opcua"
NS = 2  # first namespace registered by the server, on the Pi and on the stand-in
UA_TYPE = {"BOOL": "Boolean", "INT": "Int16", "UINT": "UInt16", "WORD": "UInt16", "DINT": "Int32", "LREAL": "Double"}
# Values kept in the history (DAQ) for trends and the F8 export.
HISTORY = {"level_tank", "tank_setpoint_m", "line.pump_speed", "alarms", "alarms_active", "alarms_unacked",
           "line.mode", "line.good", "line.rejected"}  # fmt: skip
ALARM_TEXT = {
    Alarm.ESTOP: "Emergency stop", Alarm.MOTOR_TRIP: "Conveyor thermal trip",
    Alarm.COMM_LOSS: "Link to the process lost", Alarm.TRANSFER_IN: "Bottle not at the filling station",
    Alarm.CLAMP_JAM: "Clamp cylinder jammed", Alarm.FILL_TIMEOUT: "Fill level not reached",
    Alarm.TRANSFER_OUT: "Bottle not at the check station", Alarm.TO_GATE: "Bottle not at the sorting gate",
    Alarm.EJECT_JAM: "Reject cylinder jammed", Alarm.TO_EXIT: "Bottle not at the exit",
    Alarm.EXIT_JAM: "Jam at the exit", Alarm.VALVE_LEAK: "Fill valve leaking",
    Alarm.SENSOR_STUCK: "Sensor inconsistent", Alarm.TANK_HIGH: "Tank level high",
    Alarm.TANK_LOW: "Tank level low",
}  # fmt: skip


def tag_id(path: str) -> str:
    return "t_" + path.replace(".", "_")


def tags() -> dict:
    out = {}
    for path, iec, _ in ou.NODES:
        tid = tag_id(path)
        out[tid] = {
            "id": tid,
            "name": path,
            "label": path,
            "type": UA_TYPE[iec],
            "address": f"ns={NS};s=PLC.{ou.POU}.{path}",
            "daq": {"enabled": path in HISTORY, "changed": True, "interval": 60, "restored": False},
            "init": "",
        }
    return out


def _level(text: str) -> dict:
    # checkdelay 1 s is FUXA's alarm cadence: it checks once a second and raises
    # on the second check that sees the bit, so its list lags the PLC by 1-2 s.
    return {"enabled": True, "checkdelay": 1, "min": 1, "max": 1, "timedelay": 0, "text": text,
            "group": "line", "ackmode": "float", "bkcolor": "", "color": ""}


def alarms() -> list:
    out = []
    for bit in Alarm:
        sub = _level(ALARM_TEXT[bit])
        entry = {"name": bit.name, "property": {"variableId": tag_id("alarms"), "bitmask": int(bit)}}
        # line-stopping alarms as high-high, warnings as high
        entry["highhigh" if bit & TRIP else "high"] = sub
        out.append(entry)
    return out


def project(address: str, views: list | None = None) -> dict:
    from .fuxa_views import charts, synoptic

    views = views or [synoptic()]
    return {
        "version": "1.00",
        "name": "softplc-pi5-determinism",
        "devices": {
            DEVICE_ID: {
                "id": DEVICE_ID,
                "name": "PLC",
                "type": "OPCUA",
                "enabled": True,
                # FUXA uses it as the OPC UA subscription's sampling and
                # publishing interval: at 1000 ms its values (and its history)
                # moved on a 1 s grid, too coarse for F5. 100 ms is the PLC
                # OPC UA server's own cycle (cycleTimeMs).
                "polling": 100,
                "property": {"address": address},
                "tags": tags(),
            }
        },
        "hmi": {"views": views or [], "layout": {"start": (views or [{}])[0].get("id", ""), "navigation": {},
                                                 "header": {}, "showdev": False,
                                                 # FUXA reads it without checking it exists
                                                 "inputdialog": "false"}},
        "alarms": alarms(),
        "charts": charts(),
        "server": {"id": "0", "name": "FUXA Server", "type": "FuxaServer", "property": {}, "polling": 1000},
    }


def _post(url: str, body: dict) -> None:
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=30) as r:
        r.read()


def load(fuxa: str, prj: dict, password: str) -> None:
    """Put the project in FUXA and its connection security in FUXA's own storage."""
    _post(f"{fuxa}/api/project", prj)
    security = {"mode": {"securityMode": "SignAndEncrypt", "securityPolicy": "Basic256Sha256"},
                "uid": "operator", "pwd": password}
    # FUXA serialises the value itself: send the object, not a JSON string.
    _post(f"{fuxa}/api/device", {"params": {"query": "security", "name": DEVICE_ID, "value": security}})


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--address", required=True, help="OPC UA endpoint of the PLC (or of the stand-in)")
    ap.add_argument("--views", type=Path, help="FUXA project export whose views are kept")
    ap.add_argument("--out", type=Path, help="write the project JSON (no password in it)")
    ap.add_argument("--load", metavar="FUXA_URL", help="load it into a running FUXA, e.g. http://127.0.0.1:1881")
    args = ap.parse_args(argv)
    views = None
    if args.views:
        views = json.loads(args.views.read_text(encoding="utf-8-sig")).get("hmi", {}).get("views")
    prj = project(args.address, views)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(prj, indent=2) + "\n", encoding="utf-8")
        print(f"wrote {args.out}")
    if args.load:
        pw = os.environ.get("OPCUA_OPERATOR_PASSWORD") or getpass.getpass("OPC UA password for operator: ")
        load(args.load, prj, pw)
        print(f"loaded into {args.load}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
