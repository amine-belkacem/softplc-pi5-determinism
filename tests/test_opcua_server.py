"""The OPC UA server configuration of the production program (J4, F14)."""

import json
import re
from pathlib import Path

import pytest

from softplc_lab import opcua_server as ou

ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "plc" / "production" / "pous" / "programs" / "ProductionMain.st"


def test_every_located_variable_is_a_node():
    located = re.findall(r"^\s*(\w+)\s+AT\s+%", MAIN.read_text(encoding="utf-8"), re.M)
    paths = {p for p, _, _ in ou.NODES}
    missing = sorted(set(located) - paths)
    assert not missing, f"ECHEC variables localisees sans noeud OPC UA: {missing}"
    assert len(located) == 28, f"ECHEC obtenu={len(located)} attendu=28 (les 28 signaux de docs/IO_MAP.md)"


def test_only_the_two_scada_variables_are_writable_and_never_by_the_viewer():
    srv = ou.server()["opcuaServerConfig"]
    nodes = srv["addressSpace"]["nodes"]
    viewer_w = [n["variablePath"] for n in nodes if "w" in n["permissions"]["viewer"]]
    operator_w = sorted(n["variablePath"] for n in nodes if "w" in n["permissions"]["operator"])
    assert viewer_w == [], f"ECHEC le compte lecteur peut ecrire: {viewer_w}"
    assert operator_w == ["scada_ack", "tank_setpoint_m"], f"ECHEC obtenu={operator_w}"


def test_no_anonymous_access_and_no_user_in_the_template():
    srv = ou.server()["opcuaServerConfig"]
    methods = [m for p in srv["securityProfiles"] if p["enabled"] for m in p["authMethods"]]
    assert "Anonymous" not in methods, f"ECHEC acces anonyme ouvert: {methods}"
    modes = {(p["securityPolicy"], p["securityMode"]) for p in srv["securityProfiles"] if p["enabled"]}
    assert modes == {("Basic256Sha256", "SignAndEncrypt")}, f"ECHEC obtenu={modes}"
    assert srv["users"] == [], "ECHEC le modele ne doit contenir aucun compte"


def test_no_password_is_committed_under_plc():
    hits = []
    for f in (ROOT / "plc").rglob("*.json"):
        if "build" in f.parts:
            continue
        text = f.read_text(encoding="utf-8")
        if re.search(r'"password"\s*:\s*"[^"]', text):
            hits.append(str(f.relative_to(ROOT)))
    assert not hits, f"ECHEC mot de passe dans le depot: {hits}"


def test_users_go_to_a_copy_only(tmp_path):
    project = ROOT / "plc" / "production"
    out = ou.with_users(project, tmp_path / "copy", [ou.user("viewer", "test-only-1", "viewer")])
    written = json.loads((out / "devices" / "servers" / "OpcUaServer.json").read_text(encoding="utf-8"))
    roles = [(u["username"], u["role"]) for u in written["opcuaServerConfig"]["users"]]
    assert roles == [("viewer", "viewer")], f"ECHEC obtenu={roles}"
    assert not (project / "devices" / "servers" / "OpcUaServer.json").exists(), (
        "ECHEC le projet source ne doit pas recevoir le serveur avec ses comptes"
    )


def test_refuses_empty_passwords_and_other_roles():
    with pytest.raises(ValueError):
        ou.user("viewer", "", "viewer")
    with pytest.raises(ValueError):
        ou.user("admin", "x", "engineer")


def test_verdict_by_hand():
    from softplc_lab.opcua_check import verdict

    probe = {
        "user": "viewer",
        "read": {"a": {"ok": True}, "b": {"ok": True}},
        "write": {"a": {"accepted": False, "status": "BadUserAccessDenied"}, "b": {"accepted": True}},
    }
    fails = verdict(probe, writable=())
    assert len(fails) == 1 and "ecriture acceptee sur b" in fails[0], f"ECHEC obtenu={fails}"
    assert verdict({**probe, "user": "operator"}, writable=("b",)) == [], "ECHEC b est inscriptible pour l'operateur"
