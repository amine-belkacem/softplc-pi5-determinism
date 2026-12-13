"""The synoptic screen of the SCADA, generated for FUXA 1.3.6 (J4).

Drawn by code rather than in FUXA's editor so that it is reproducible and
reviewed like the rest: plain SVG for the static drawing, and FUXA elements
(the markup of FUXA's own demo project) bound to the PLC's tags.

* the line: presence sensors, end switches and actuators as indicators;
* the tank: level bar, set point (input, written to the PLC by the operator
  account), pump command;
* every alarm with two indicators bound directly to its bit: active
  (alarms_active) and unacknowledged (alarms_unacked). They follow the PLC at
  the OPC UA rate, unlike FUXA's alarm list which checks once a second; F5 is
  measured on them;
* the acknowledge button (writes scada_ack);
* the counters, the line mode and step, and a trend of the tank level.
"""

from __future__ import annotations

from .fuxa_project import DEVICE_ID, tag_id
from .fuxa_project import ALARM_TEXT
from .sequence import Alarm

W, H = 1280, 900
GREY, TEAL, VIOLET, MAGENTA, YELLOW = "#8a8986", "#1baf7a", "#6250d6", "#e87ba4", "#eda100"
CHART_ID = "chart_tank"


class View:
    def __init__(self) -> None:
        self.svg: list[str] = []
        self.items: dict = {}

    def _prop(self, tag: str, **extra) -> dict:
        p = {"events": [], "variable": tag, "variableId": tag_id(tag), "variableSrc": DEVICE_ID,
             "alarmId": "", "alarmSrc": "", "alarm": "", "alarmColor": ""}
        p.update(extra)
        return p

    def text(self, x, y, s, size=14, weight="normal", color="#000000", anchor="start"):
        self.svg.append(f'<text x="{x}" y="{y}" font-family="sans-serif" font-size="{size}" '
                        f'font-weight="{weight}" fill="{color}" text-anchor="{anchor}">{s}</text>')

    def rect(self, x, y, w, h, fill="none", stroke="#000000", rx=0):
        self.svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}"/>')

    def lamp(self, key, x, y, tag, on=TEAL, bitmask=None, r=11):
        gid = f"GSE_{key}"
        self.svg.append(
            f'<g id="{gid}" type="svg-ext-gauge_semaphore" fill="#000000" font-size="14" stroke="#000000" '
            f'font-family="sans-serif"><ellipse id="{gid}_e" cx="{x}" cy="{y}" rx="{r}" ry="{r}" '
            f'fill="{GREY}" stroke="#000000"/></g>')
        extra = {"ranges": [{"type": "range", "min": "0", "max": "0", "color": GREY},
                            {"type": "range", "min": "1", "max": "1", "color": on}]}
        if bitmask is not None:
            extra["bitmask"] = bitmask
        self.items[gid] = {"id": gid, "type": "svg-ext-gauge_semaphore", "name": key,
                           "property": self._prop(tag, **extra), "label": "HtmlSemaphore"}

    def value(self, key, x, y, tag, size=16, unit=""):
        gid = f"VAL_{key}"
        self.svg.append(
            f'<g text-anchor="start" font-family="sans-serif" stroke-width="0" font-size="{size}" fill="none" '
            f'type="svg-ext-value" id="{gid}"><text y="{y}" x="{x}" xml:space="preserve" text-anchor="start" '
            f'font-family="sans-serif" font-size="{size}" fill="#000000" id="{gid}_t" stroke-width="0">##.##</text></g>')
        ranges = [{"type": "unit", "min": -1e9, "max": 1e9, "text": unit}] if unit else []
        self.items[gid] = {"id": gid, "type": "svg-ext-value", "name": key,
                           "property": self._prop(tag, ranges=ranges), "label": "Value"}

    def progress(self, key, x, y, w, h, tag, vmax, color=VIOLET):
        gid = f"GXP_{key}"
        self.svg.append(
            f'<g font-family="sans-serif" font-size="14" type="svg-ext-gauge_progress" id="{gid}">'
            f'<rect fill="#dededeff" height="{h}" width="{w}" y="{y}" x="{x}" id="A-{gid}"/>'
            f'<rect fill="{color}" height="{h / 2}" width="{w}" y="{y + h / 2}" x="{x}" id="B-{gid}"/>'
            f'<foreignObject font-size="14" id="H-{gid}" width="{w}" height="{h}" y="{y}" x="{x}"/></g>')
        self.items[gid] = {"id": gid, "type": "svg-ext-gauge_progress", "name": key, "label": "HtmlProgress",
                           "property": self._prop(tag, ranges=[{"type": "minmax", "min": 0, "max": vmax,
                                                                "style": [True, True], "color": color}])}

    def button(self, key, x, y, w, h, label, tag, value, color=VIOLET):
        gid = f"HXB_{key}"
        self.svg.append(
            f'<g id="{gid}" type="svg-ext-html_button" fill="#FFFFFF" font-size="14" font-family="sans-serif" '
            f'text-anchor="right" stroke="#000000"><rect stroke-width="0" x="{x}" y="{y}" width="{w}" height="{h}" '
            f'fill="{color}" id="{gid}_r"/><foreignObject x="{x}" y="{y}" height="{h}" width="{w}" id="H-{gid}">'
            f'<BUTTON style="width: 100%; height: 100%; background-color: {color}; color: rgb(255, 255, 255);" '
            f'class="md-btn md-btn-raised" id="B-{gid}">{label}</BUTTON></foreignObject></g>')
        self.items[gid] = {"id": gid, "type": "svg-ext-html_button", "name": label, "label": "HtmlButton",
                           "property": self._prop(tag, events=[{"type": "click", "action": "onSetValue",
                                                                "actparam": value}])}

    def input(self, key, x, y, w, h, tag):
        gid = f"HXI_{key}"
        self.svg.append(
            f'<g stroke="#000000" text-anchor="right" font-family="sans-serif" font-size="14" fill="#f1f1f1ff" '
            f'type="svg-ext-html_input" id="{gid}"><rect stroke="null" fill="#ffffff" id="{gid}_r" height="{h}" '
            f'width="{w}" y="{y}" x="{x}" stroke-width="0"/><foreignObject id="H-{gid}" width="{w}" height="{h}" '
            f'y="{y}" x="{x}"><INPUT style="width: calc(100% - 7px); height: calc(100% - 7px); text-align: right; '
            f'border: 1px solid #8a8986;" type="text" id="I-{gid}"/></foreignObject></g>')
        self.items[gid] = {"id": gid, "type": "svg-ext-html_input", "name": key, "label": "HtmlInput",
                           "property": self._prop(tag)}

    def chart(self, key, x, y, w, h):
        gid = f"HXC_{key}"
        self.svg.append(
            f'<g id="{gid}" type="svg-ext-html_chart" fill="#FFFFFF" font-size="14" font-family="sans-serif" '
            f'text-anchor="right" stroke="#000000"><rect stroke-width="0" x="{x}" y="{y}" width="{w}" height="{h}" '
            f'id="{gid}_r" fill="#ffffff"/><foreignObject x="{x}" y="{y}" height="{h}" width="{w}" id="H-{gid}">'
            f'<DIV style="width: 100%; height: 100%;" id="D-{gid}"></DIV></foreignObject></g>')
        self.items[gid] = {"id": gid, "type": "svg-ext-html_chart", "name": key, "label": "HtmlChart",
                           "property": {"id": CHART_ID, "type": "realtime1"}}

    def svgcontent(self) -> str:
        body = "\n  ".join(self.svg)
        return (f'<svg width="{W}" height="{H}" xmlns="http://www.w3.org/2000/svg" '
                f'xmlns:svg="http://www.w3.org/2000/svg" xmlns:html="http://www.w3.org/1999/xhtml">\n'
                f' <g>\n  <title>Layer 1</title>\n  {body}\n </g>\n</svg>')


def synoptic() -> dict:
    v = View()
    v.text(30, 40, "Bottling line - OpenPLC on Raspberry Pi 5", size=22, weight="bold")
    v.text(30, 66, "mode: 0 stopped, 1 running, 2 stopping, 3 fault", size=12, color=GREY)

    # status block
    v.text(30, 100, "Mode", size=14)
    v.value("mode", 110, 100, "line.mode")
    v.text(160, 100, "Step", size=14)
    v.value("phase", 210, 100, "line.phase")
    v.text(270, 100, "Good", size=14)
    v.value("good", 320, 100, "line.good")
    v.text(380, 100, "Rejected", size=14)
    v.value("rejected", 460, 100, "line.rejected")
    v.text(30, 130, "Run", size=14)
    v.lamp("lamp_run", 75, 125, "lamp_run", TEAL)
    v.text(100, 130, "Fault", size=14)
    v.lamp("lamp_fault", 150, 125, "lamp_fault", MAGENTA)

    # the line
    y0 = 200
    v.rect(30, y0, 800, 18, fill="#dededeff", stroke=GREY, rx=4)
    v.text(30, y0 - 12, "Conveyor", size=14)
    v.lamp("conveyor_run", 110, y0 - 17, "conveyor_run", TEAL)
    for key, x, label in (("s1_entry", 60, "S1 entry"), ("s2_fill", 260, "S2 fill"), ("s3_check", 460, "S3 check"),
                          ("s4_gate", 610, "S4 gate"), ("s5_good", 780, "S5 good")):
        v.lamp(key, x, y0 + 45, key, TEAL)
        v.text(x, y0 + 75, label, size=12, anchor="middle")
    v.lamp("s6_reject", 610, y0 + 120, "s6_reject", TEAL)
    v.text(610, y0 + 150, "S6 reject bin", size=12, anchor="middle")
    v.text(230, y0 + 195, "Filling station", size=14, weight="bold")
    for i, (key, label, color) in enumerate((("fill_valve", "Valve", VIOLET), ("clamp_extend", "Clamp out", VIOLET),
                                             ("clamp_extended", "Clamp extended", TEAL),
                                             ("clamp_retracted", "Clamp retracted", TEAL))):
        v.lamp(key, 240, y0 + 225 + 30 * i, key, color)
        v.text(260, y0 + 230 + 30 * i, label, size=12)
    v.text(430, y0 + 195, "Sorting gate", size=14, weight="bold")
    for i, (key, label, color) in enumerate((("eject_extend", "Ejector out", VIOLET),
                                             ("eject_extended", "Ejector extended", TEAL),
                                             ("eject_retracted", "Ejector retracted", TEAL))):
        v.lamp(key, 440, y0 + 225 + 30 * i, key, color)
        v.text(460, y0 + 230 + 30 * i, label, size=12)
    v.text(640, y0 + 195, "Operator", size=14, weight="bold")
    for i, (key, label) in enumerate((("estop_ok", "E-stop healthy"), ("motor_ok", "Thermal healthy"),
                                      ("pb_stop_ok", "Stop not pressed"))):
        v.lamp(key, 650, y0 + 225 + 30 * i, key, TEAL)
        v.text(670, y0 + 230 + 30 * i, label, size=12)

    # the tank
    v.text(880, 100, "Buffer tank", size=16, weight="bold")
    v.progress("tank", 890, 120, 60, 260, "level_tank", 10000)
    v.text(890, 400, "level (0.1 mm counts)", size=11, color=GREY)
    v.value("level_tank", 890, 420, "level_tank")
    v.text(980, 150, "Set point (m)", size=13)
    v.value("tank_sp", 980, 175, "tank_setpoint_m")
    v.input("tank_sp_in", 1060, 158, 80, 24, "tank_setpoint_m")
    v.text(980, 210, "Pump command (0-1)", size=13)
    v.value("pump", 980, 235, "line.pump_speed")
    v.chart("tank", 860, 440, 400, 190)

    # alarms: two indicators per bit, bound to the PLC words (F5 is measured on them)
    ya = 580
    v.text(30, ya, "Alarms", size=16, weight="bold")
    v.text(300, ya, "active", size=12, color=GREY, anchor="middle")
    v.text(350, ya, "unacked", size=12, color=GREY, anchor="middle")
    v.button("ack", 600, ya - 22, 160, 32, "Acknowledge", "scada_ack", "1", VIOLET)
    for i, bit in enumerate(Alarm):
        col, row = divmod(i, 8)
        x, y = 30 + 420 * col, ya + 25 + 26 * row
        v.text(x, y + 5, f"{bit.bit_length() - 1:2d} {ALARM_TEXT[bit]}", size=12)
        v.lamp(f"act_{bit.name}", x + 270, y, "alarms_active", MAGENTA, int(bit), r=9)
        v.lamp(f"unack_{bit.name}", x + 320, y, "alarms_unacked", YELLOW, int(bit), r=9)

    return {"id": "v_synoptic", "name": "Synoptic", "profile": {"width": W, "height": H, "bkcolor": "#ffffffff"},
            "items": v.items, "variables": {}, "svgcontent": v.svgcontent()}


def charts() -> list:
    return [{"id": CHART_ID, "name": "Tank level", "lines": [
        {"id": tag_id("level_tank"), "name": "level (0.1 mm)", "device": "PLC", "color": VIOLET},
    ]}]
