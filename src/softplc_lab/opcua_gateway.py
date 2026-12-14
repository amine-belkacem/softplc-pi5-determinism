"""A stand-in for the PLC's OPC UA server on the PC, to build the SCADA (J4).

    softplc-opcua-gateway --scenario scenarios/run.toml [--port 4841]

Same namespace, same 51 node ids, same types, same two accounts and the same
security profile (Basic256Sha256, sign and encrypt, user name) as the OPC UA
server of the production program on the Pi (softplc_lab.opcua_server). The
values come from the live simulator driven by the Python reference sequence,
which the ST program equals scan by scan. FUXA can be built and tried against
it without the Pi; the measurements of the SCADA (F5, F8) are made on the Pi.

The two passwords are read at the prompt (or from OPCUA_VIEWER_PASSWORD and
OPCUA_OPERATOR_PASSWORD) and only live in this process.
"""

from __future__ import annotations

import argparse
import asyncio
import dataclasses
import getpass
import os
import sys
import tempfile
from pathlib import Path

from . import io_map as io
from . import opcua_server as ou
from .sequence import Mode
from .simulator import Scenario, Simulator, input_bits, input_words, output_registers

MODE_NUMBER = {Mode.STOPPED: 0, Mode.RUNNING: 1, Mode.STOPPING: 2, Mode.FAULT: 3}
FEATURES = (
    "f1_transfer_s", "f2_stroke_s", "f3_fill_s", "f4_slope_m_s", "f5_sensor_gap_m",
    "f6_level_std_m", "t1_tank_level_m", "t2_pump_cmd",
)  # fmt: skip


def _signed(sig: io.Signal, reg: int) -> int:
    return reg - 0x10000 if getattr(sig, "signed", False) and reg >= 0x8000 else reg


def snapshot(sim: Simulator) -> dict:
    """Every node's value, as the PLC program would hold it after this scan."""
    ref = sim.reference
    inp = sim.inputs
    vals: dict = {}
    if inp is not None:
        for sig, bit in zip(io.signals_in(io.Table.INPUT_BIT), input_bits(inp)):
            vals[sig.name.lower()] = bool(bit)
        for sig, reg in zip(io.signals_in(io.Table.INPUT_WORD), input_words(inp, sim.sim_alive)):
            vals[sig.name.lower()] = _signed(sig, reg)
    coils, words = output_registers(ref.outputs(), sim.stats.steps)
    for sig, bit in zip(io.signals_in(io.Table.OUTPUT_BIT), coils):
        vals[sig.name.lower()] = bool(bit)
    for sig, reg in zip(io.signals_in(io.Table.OUTPUT_WORD), words):
        vals[sig.name.lower()] = reg
    vals["alarms_active"] = int(ref.active)
    vals["alarms_unacked"] = int(ref.unacked)
    vals["tank_setpoint_m"] = float(ref.tank_setpoint_m)
    vals["line.mode"] = MODE_NUMBER[ref.mode]
    vals["line.phase"] = int(ref.phase)
    vals["line.good"] = sum(not b.s2_rejected for b in ref.bottles)
    vals["line.rejected"] = sum(b.s2_rejected for b in ref.bottles)
    vals["line.pump_speed"] = float(ref._pump)
    last = ref.bottles[-1] if ref.bottles else None
    for name in FEATURES:
        v = getattr(last, name) if last else 0.0
        vals[f"line.fc.{name}"] = 0.0 if v != v else float(v)  # NaN -> 0, the ST block's convention
    vals["line.fc.check_level_m"] = float(last.s1_check_level_m) if last else 0.0
    vals["line.fc.f4_valid"] = bool(last) and last.f4_slope_m_s == last.f4_slope_m_s
    vals["line.fc.settle_valid"] = bool(last) and last.f5_sensor_gap_m == last.f5_sensor_gap_m
    vals["line.fc.interrupted"] = bool(last and last.interrupted)
    vals["line.fc.ready"] = False
    vals["line.fc.bottles"] = len(ref.bottles)
    return vals


async def serve(scenario: Scenario, port: int, passwords: dict[str, str], workdir: Path,
                modbus_port: int = 5021) -> None:
    from asyncua import Server, ua
    from asyncua.crypto.cert_gen import setup_self_signed_certificate
    from asyncua.crypto.permission_rules import PermissionRuleset
    from asyncua.server.user_managers import UserManager
    from asyncua.crypto.permission_rules import User, UserRole
    from cryptography.x509.oid import ExtendedKeyUsageOID

    class Users(UserManager):
        def get_user(self, iserver, username=None, password=None, certificate=None):
            if username in passwords and password == passwords[username]:
                # UserRole.User: asyncua then checks each node's write access
                # (Admin would bypass it).
                return User(role=UserRole.User, name=username)
            return None

    class Rules(PermissionRuleset):
        """Both accounts read; the viewer may not write at all. Which nodes
        accept the operator's writes is set on the nodes: the two SCADA ones."""

        write = ua.NodeId(ua.ObjectIds.WriteRequest_Encoding_DefaultBinary)

        def check_validity(self, user, action_type_id, body):
            if user is None or user.role == UserRole.Anonymous:
                return False
            if action_type_id == self.write:
                return user.name == "operator"
            return True

    server = Server(user_manager=Users())
    await server.init()
    server.set_endpoint(f"opc.tcp://127.0.0.1:{port}/openplc/opcua")
    server.set_server_name("softplc-pi5-determinism (PC stand-in)")
    cert, key = workdir / "server_cert.der", workdir / "server_key.pem"
    uri = "urn:openplc:opcua:server"
    await setup_self_signed_certificate(
        key, cert, uri, "localhost", [ExtendedKeyUsageOID.SERVER_AUTH], {"commonName": "softplc-gateway"}
    )
    await server.load_certificate(str(cert))
    await server.load_private_key(str(key))
    server.set_security_policy([ua.SecurityPolicyType.Basic256Sha256_SignAndEncrypt], permission_ruleset=Rules())
    server.set_identity_tokens([ua.UserNameIdentityToken])

    ns = await server.register_namespace(ou.server()["opcuaServerConfig"]["addressSpace"]["namespaceUri"])
    folder = await server.nodes.objects.add_folder(ns, "PLC")
    vtype = {"BOOL": ua.VariantType.Boolean, "INT": ua.VariantType.Int16, "UINT": ua.VariantType.UInt16,
             "WORD": ua.VariantType.UInt16, "DINT": ua.VariantType.Int32, "LREAL": ua.VariantType.Double}
    zero = {"BOOL": False, "LREAL": 0.0}
    nodes = {}
    for path, iec, writable in ou.NODES:
        nid = ua.NodeId(f"PLC.{ou.POU}.{path}", ns)
        var = await folder.add_variable(nid, path.split(".")[-1], ua.Variant(zero.get(iec, 0), vtype[iec]))
        if writable:
            await var.set_writable()
        nodes[path] = (var, vtype[iec])

    sim = Simulator(scenario, driver="reference")
    ref = sim.reference
    scan = ref.scan
    pending_ack = {"on": False}

    def scan_with_scada(inp):
        if pending_ack["on"]:
            inp = dataclasses.replace(inp, pb_ack=True)
            pending_ack["on"] = False
        return scan(inp)

    ref.scan = scan_with_scada
    # The PLC starts with tank_setpoint_m := 0.5 (ProductionMain); the node must
    # start there too, or the loop below would set the reference to 0.10 m.
    await nodes["tank_setpoint_m"][0].write_value(ua.Variant(float(ref.tank_setpoint_m), ua.VariantType.Double))
    # The line runs in real time; its Modbus side is not used, but it needs a free port.
    sim.start("127.0.0.1", modbus_port)
    print(f"OPC UA stand-in on opc.tcp://127.0.0.1:{port}/openplc/opcua (scenario seed {scenario.seed})")
    async with server:
        while not sim.wait(0.0):
            # SCADA writes -> the PLC: what the program does with scada_ack and tank_setpoint_m
            if await nodes["scada_ack"][0].read_value():
                pending_ack["on"] = True
                await nodes["scada_ack"][0].write_value(ua.Variant(False, ua.VariantType.Boolean))
            sp = await nodes["tank_setpoint_m"][0].read_value()
            ref.tank_setpoint_m = min(max(float(sp), 0.10), 0.90)
            for path, value in snapshot(sim).items():
                if path in ("scada_ack", "tank_setpoint_m") or path not in nodes:
                    continue
                var, vt = nodes[path]
                await var.write_value(ua.Variant(value, vt))
            await asyncio.sleep(0.1)  # cycleTimeMs 100, like the plugin
    sim.stop()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scenario", type=Path, help="TOML scenario (default: run from start)")
    ap.add_argument("--port", type=int, default=4841)
    args = ap.parse_args(argv)
    scenario = Scenario.load(args.scenario) if args.scenario else Scenario(running_at_start=True)
    passwords = {}
    for user in ("viewer", "operator"):
        pw = os.environ.get(f"OPCUA_{user.upper()}_PASSWORD") or getpass.getpass(f"OPC UA password for {user}: ")
        passwords[user] = pw
    with tempfile.TemporaryDirectory() as tmp:
        try:
            asyncio.run(serve(scenario, args.port, passwords, Path(tmp)))
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
