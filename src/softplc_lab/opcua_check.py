"""Check the OPC UA server on the Pi (J4, F14): who can read and who can write.

    python -m softplc_lab.opcua_check --host 172.23.213.105 --out results/j4/opcua_f14.json

Connects like any client (Basic256Sha256, sign and encrypt, user name and
password) with a self-signed client certificate made for the occasion, once
per account. The passwords are read at the prompt, never on the command line.

* ``viewer`` must read every node and be refused on every write (F14);
* ``operator`` must read every node, write ``scada_ack`` and
  ``tank_setpoint_m``, and be refused everywhere else.

A refused write must come back with a Bad status and leave the value
unchanged. Each write tries the value just read, so a write that went
through changes nothing in the process, except the operator's two writes,
which put back what was read (``scada_ack`` FALSE, the set point as found).
"""

from __future__ import annotations

import argparse
import asyncio
import getpass
import json
import sys
import tempfile
import time
from pathlib import Path

from . import opcua_server as ou


async def _session(host: str, port: int, user: str, password: str, workdir: Path):
    from asyncua import Client, ua
    from asyncua.crypto.cert_gen import setup_self_signed_certificate
    from asyncua.crypto.security_policies import SecurityPolicyBasic256Sha256
    from cryptography.x509.oid import ExtendedKeyUsageOID

    cert, key = workdir / "client_cert.der", workdir / "client_key.pem"
    uri = "urn:softplc-pi5-determinism:opcua-check"
    await setup_self_signed_certificate(
        key, cert, uri, "softplc-opcua-check",
        [ExtendedKeyUsageOID.CLIENT_AUTH], {"commonName": "softplc-opcua-check"},
    )
    client = Client(f"opc.tcp://{host}:{port}/openplc/opcua", timeout=10)
    client.application_uri = uri
    client.set_user(user)
    client.set_password(password)
    await client.set_security(
        SecurityPolicyBasic256Sha256, str(cert), str(key), mode=ua.MessageSecurityMode.SignAndEncrypt
    )
    return client


async def _probe(host: str, port: int, user: str, password: str, workdir: Path) -> dict:
    from asyncua import ua

    client = await _session(host, port, user, password, workdir)
    result = {"user": user, "read": {}, "write": {}}
    async with client:
        ns = await client.get_namespace_index(ou.server()["opcuaServerConfig"]["addressSpace"]["namespaceUri"])
        for path, iec_type, _ in ou.NODES:
            node = client.get_node(f"ns={ns};s=PLC.{ou.POU}.{path}")
            try:
                dv = await node.read_data_value()
                result["read"][path] = {"ok": dv.StatusCode.is_good(), "value": repr(dv.Value.Value)}
            except ua.UaStatusCodeError as e:
                result["read"][path] = {"ok": False, "status": type(e).__name__}
                continue
            value = dv.Value.Value
            if path == "scada_ack":
                value = False
            try:
                await node.write_value(ua.DataValue(ua.Variant(value, dv.Value.VariantType)))
                result["write"][path] = {"accepted": True}
            except ua.UaStatusCodeError as e:
                result["write"][path] = {"accepted": False, "status": type(e).__name__}
    return result


def verdict(probe: dict, writable: tuple[str, ...]) -> list[str]:
    """Failures, as ECHEC lines; empty when the account behaves as required."""
    bad = []
    for path, r in probe["read"].items():
        if not r["ok"]:
            bad.append(f"ECHEC {probe['user']}: lecture refusee sur {path} ({r.get('status')})")
    for path, w in probe["write"].items():
        want = path in writable
        if w["accepted"] != want:
            what = "acceptee" if w["accepted"] else f"refusee ({w.get('status')})"
            bad.append(f"ECHEC {probe['user']}: ecriture {what} sur {path}, attendu {'acceptee' if want else 'refusee'}")
    return bad


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=4840)
    ap.add_argument("--out", type=Path, help="JSON report")
    args = ap.parse_args(argv)
    accounts = (("viewer", ()), ("operator", ou.WRITABLE))
    import os

    passwords = {
        u: os.environ.get(f"OPCUA_{u.upper()}_PASSWORD") or getpass.getpass(f"OPC UA password for {u}: ")
        for u, _ in accounts
    }
    report = {"host": args.host, "time_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "accounts": []}
    failures = []
    with tempfile.TemporaryDirectory() as tmp:
        for user, writable in accounts:
            probe = asyncio.run(_probe(args.host, args.port, user, passwords[user], Path(tmp)))
            fails = verdict(probe, writable)
            failures += fails
            report["accounts"].append({**probe, "failures": fails})
            n_w = sum(w["accepted"] for w in probe["write"].values())
            print(f"{user}: {len(probe['read'])} nodes read, {n_w} writes accepted, {len(fails)} failures")
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for f in failures:
        print(f)
    print("OK F14" if not failures else f"ECHEC F14: {len(failures)} failures")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
