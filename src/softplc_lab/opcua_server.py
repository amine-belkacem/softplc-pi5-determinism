"""OPC UA server of the production program, in the OpenPLC Editor 4.4.1 format (J4).

The address space is the process seen by the SCADA: every located input and
output of ProductionMain, the line state (mode, step, counters, alarms and
their ISA-18.2 words) and the per-bottle features. Three roles exist in the
OpenPLC v4 plugin; this project uses two accounts:

* ``viewer``: reads every node, writes none (F14);
* ``operator`` (the SCADA): reads every node, writes only ``scada_ack`` and
  ``tank_setpoint_m``.

The editor stores OPC UA passwords in clear in the project file, so the
committed template has no users. ``with_users`` adds them to a copy of the
project made at upload time (tools/upload_plc.ps1 -WithOpcUa), from
passwords typed at the prompt, and that copy is deleted after the upload.
"""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

POU = "ProductionMain"

# (variable path in ProductionMain, IEC type, operator may write)
NODES: tuple[tuple[str, str, bool], ...] = (
    *((name, "BOOL", False) for name in (
        "s1_entry", "s2_fill", "s3_check", "s4_gate", "s5_good", "s6_reject",
        "clamp_extended", "clamp_retracted", "eject_extended", "eject_retracted",
        "motor_ok", "estop_ok", "pb_start", "pb_stop_ok", "pb_ack",
    )),
    ("level_fill", "INT", False),
    ("level_check", "INT", False),
    ("level_tank", "UINT", False),
    ("sim_alive", "UINT", False),
    *((name, "BOOL", False) for name in (
        "conveyor_run", "fill_valve", "clamp_extend", "eject_extend", "lamp_run", "lamp_fault",
    )),
    ("plc_alive", "UINT", False),
    ("pump_speed", "UINT", False),
    ("alarms", "WORD", False),
    ("alarms_active", "WORD", False),
    ("alarms_unacked", "WORD", False),
    ("scada_ack", "BOOL", True),
    ("tank_setpoint_m", "LREAL", True),
    ("line.mode", "INT", False),
    ("line.phase", "INT", False),
    ("line.good", "DINT", False),
    ("line.rejected", "DINT", False),
    ("line.pump_speed", "LREAL", False),
    *((f"line.fc.{name}", "LREAL", False) for name in (
        "f1_transfer_s", "f2_stroke_s", "f3_fill_s", "f4_slope_m_s", "f5_sensor_gap_m",
        "f6_level_std_m", "t1_tank_level_m", "t2_pump_cmd", "check_level_m",
    )),
    *((f"line.fc.{name}", "BOOL", False) for name in ("f4_valid", "settle_valid", "interrupted", "ready")),
    ("line.fc.bottles", "DINT", False),
)  # fmt: skip

WRITABLE = tuple(path for path, _, w in NODES if w)


def _display(path: str) -> str:
    return " ".join(w.capitalize() for w in path.split(".")[-1].split("_"))


def node(path: str, iec_type: str, writable: bool) -> dict:
    rw = "rw" if writable else "r"
    return {
        "id": f"{POU}.{path}",
        "pouName": POU,
        "variablePath": path,
        "variableType": iec_type,
        "nodeId": f"PLC.{POU}.{path}",  # the editor's generateNodeId
        "browseName": path.split(".")[-1],
        "displayName": _display(path),
        "description": "",
        "permissions": {"viewer": "r", "operator": rw, "engineer": rw},
        "nodeType": "variable",
    }


def server(users: list[dict] | None = None, bind: str = "0.0.0.0") -> dict:
    """The devices/servers/OpcUaServer.json content (PLCServer, protocol opcua).

    ``bind`` should be the Pi's address on the bench network: with 0.0.0.0 the
    OpenPLC v4.4.1 plugin picks an address itself, and on this Pi it fell back
    to the host name, which resolves to 127.0.1.1, so the server could only be
    reached from the Pi (2026-12-13).
    """
    return {
        "name": "OpcUaServer",
        "protocol": "opcua",
        "opcuaServerConfig": {
            "server": {
                "enabled": True,
                "name": "softplc-pi5-determinism",
                "applicationUri": "urn:openplc:opcua:server",
                "productUri": "urn:openplc:runtime",
                "bindAddress": bind,
                "port": 4840,
                "endpointPath": "/openplc/opcua",
            },
            # No anonymous access: every client signs, encrypts and logs in.
            "securityProfiles": [
                {
                    "id": "signed-encrypted",
                    "name": "signed_encrypted",
                    "enabled": True,
                    "securityPolicy": "Basic256Sha256",
                    "securityMode": "SignAndEncrypt",
                    "authMethods": ["Username"],
                }
            ],
            "security": {
                "serverCertificateStrategy": "auto_self_signed",
                "serverCertificateCustom": None,
                "serverPrivateKeyCustom": None,
                "trustedClientCertificates": [],
            },
            "users": users or [],
            "cycleTimeMs": 100,
            "addressSpace": {
                "namespaceUri": "urn:softplc-pi5-determinism:production",
                "nodes": [node(*n) for n in NODES],
            },
        },
    }


def user(username: str, password: str, role: str) -> dict:
    if role not in ("viewer", "operator"):
        raise ValueError(f"role {role!r} is not used in this project")
    if not password:
        raise ValueError(f"empty password for {username}")
    return {
        "id": username,
        "type": "password",
        "username": username,
        "password": password,
        "passwordHash": None,
        "certificateId": None,
        "role": role,
    }


def with_users(project: Path, out: Path, users: list[dict], bind: str = "0.0.0.0") -> Path:
    """Copy ``project`` to ``out`` with the OPC UA server and its users added."""
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(project, out, ignore=shutil.ignore_patterns("build"))
    servers = out / "devices" / "servers"
    servers.mkdir(parents=True, exist_ok=True)
    (servers / "OpcUaServer.json").write_text(json.dumps(server(users, bind), indent=2) + "\n", encoding="utf-8")
    return out


def main(argv: list[str] | None = None) -> int:
    """python -m softplc_lab.opcua_server PROJECT OUT

    Reads the two passwords from the environment variables OPCUA_VIEWER_PASSWORD
    and OPCUA_OPERATOR_PASSWORD (set by tools/upload_plc.ps1 for its own
    process only), the address to bind from OPCUA_BIND, and writes the
    project copy with users to OUT.
    """
    import os

    args = sys.argv[1:] if argv is None else argv
    if len(args) != 2:
        print(main.__doc__)
        return 2
    users = [
        user("viewer", os.environ.get("OPCUA_VIEWER_PASSWORD", ""), "viewer"),
        user("operator", os.environ.get("OPCUA_OPERATOR_PASSWORD", ""), "operator"),
    ]
    out = with_users(Path(args[0]), Path(args[1]), users, os.environ.get("OPCUA_BIND", "0.0.0.0"))
    print(f"project with OPC UA users written to {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
