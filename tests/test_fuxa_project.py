"""The FUXA project of the bench (J4): tags, alarms, no password."""

import json

from softplc_lab import fuxa_project as fp
from softplc_lab import opcua_server as ou
from softplc_lab.sequence import Alarm

PRJ = fp.project("opc.tcp://192.0.2.1:4840/openplc/opcua")


def test_one_tag_per_plc_node_with_the_same_node_id():
    tags = PRJ["devices"][fp.DEVICE_ID]["tags"]
    assert len(tags) == len(ou.NODES) == 51, f"ECHEC obtenu={len(tags)} attendu=51"
    t = tags["t_tank_setpoint_m"]
    assert (t["address"], t["type"]) == ("ns=2;s=PLC.ProductionMain.tank_setpoint_m", "Double"), f"ECHEC obtenu={t}"


def test_one_alarm_per_bit_of_alarms_with_its_mask():
    alarms = {a["name"]: a for a in PRJ["alarms"]}
    assert len(alarms) == 15, f"ECHEC obtenu={len(alarms)} attendu=15"
    estop, high = alarms["ESTOP"], alarms["TANK_HIGH"]
    assert estop["property"] == {"variableId": "t_alarms", "bitmask": 1}, f"ECHEC obtenu={estop['property']}"
    assert "highhigh" in estop and "high" in high, "ECHEC arret de ligne en highhigh, avertissement en high"
    assert high["property"]["bitmask"] == int(Alarm.TANK_HIGH) == 8192, "ECHEC masque TANK_HIGH attendu 8192"


def test_no_password_in_the_file():
    text = json.dumps(PRJ).lower()
    assert "pwd" not in text and "password" not in text, "ECHEC un mot de passe dans le projet FUXA"
