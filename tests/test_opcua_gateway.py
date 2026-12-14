"""The PC stand-in for the PLC's OPC UA server gives the same rights as the Pi (J4)."""

import asyncio
import threading
import time

import pytest

asyncua = pytest.importorskip("asyncua")

from softplc_lab import opcua_check, opcua_gateway  # noqa: E402
from softplc_lab import opcua_server as ou  # noqa: E402
from softplc_lab.simulator import Scenario  # noqa: E402

PASSWORDS = {"viewer": "test-only-viewer", "operator": "test-only-operator"}


def free_port() -> int:
    import socket

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_stand_in_rights_match_f14(tmp_path):
    port = free_port()
    t = threading.Thread(
        target=lambda: asyncio.run(opcua_gateway.serve(Scenario(running_at_start=True, duration_s=40.0),
                                                       port, PASSWORDS, tmp_path / "srv", free_port())),
        daemon=True,
    )
    (tmp_path / "srv").mkdir()
    t.start()
    time.sleep(6.0)
    results = {}
    for user, writable in (("viewer", ()), ("operator", ou.WRITABLE)):
        (tmp_path / user).mkdir()
        probe = asyncio.run(opcua_check._probe("127.0.0.1", port, user, PASSWORDS[user], tmp_path / user))
        results[user] = opcua_check.verdict(probe, writable)
        assert len(probe["read"]) == 51, f"ECHEC obtenu={len(probe['read'])} noeuds lus attendu=51"
        accepted = sorted(p for p, w in probe["write"].items() if w["accepted"])
        assert accepted == sorted(writable), f"ECHEC {user}: ecritures acceptees {accepted}"
    assert results == {"viewer": [], "operator": []}, f"ECHEC {results}"


def test_stand_in_starts_at_the_plc_set_point(tmp_path):
    """ProductionMain starts with tank_setpoint_m := 0.5; the stand-in must too."""
    from asyncua import Client

    port = free_port()
    (tmp_path / "srv").mkdir()
    t = threading.Thread(
        target=lambda: asyncio.run(opcua_gateway.serve(Scenario(running_at_start=True, duration_s=20.0),
                                                       port, PASSWORDS, tmp_path / "srv", free_port())),
        daemon=True,
    )
    t.start()
    time.sleep(5.0)

    async def read():
        client = await opcua_check._session("127.0.0.1", port, "viewer", PASSWORDS["viewer"], tmp_path)
        async with client:
            return await client.get_node("ns=2;s=PLC.ProductionMain.tank_setpoint_m").read_value()

    sp = asyncio.run(read())
    assert sp == 0.5, f"ECHEC consigne cuve obtenu={sp} attendu=0.5"
