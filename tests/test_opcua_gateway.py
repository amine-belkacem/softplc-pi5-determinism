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


def test_stand_in_rights_match_f14(tmp_path):
    port = 4900 + int(time.time()) % 50
    t = threading.Thread(
        target=lambda: asyncio.run(opcua_gateway.serve(Scenario(running_at_start=True, duration_s=40.0),
                                                       port, PASSWORDS, tmp_path / "srv")),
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
