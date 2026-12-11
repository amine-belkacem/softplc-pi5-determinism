// Drawing of the bottling line from one trace sample (src/softplc_lab/trace.py).
// Live: polls the simulator every 100 ms. Replay: plays a recorded trace file,
// with no server behind it (online demo, F12).
"use strict";

const PAL = {
  teal: "#1baf7a", violet: "#6250d6", magenta: "#e87ba4", yellow: "#eda100",
  green: "#008300", grey: "#8a8986", ink: "#2b2b2b", light: "#ecebe7", steel: "#b9b7b1",
};
const PHASES = ["transfer in", "clamp", "fill", "settle", "unclamp", "transfer out",
  "check", "to gate", "eject", "eject back", "to exit"];
const NS = "http://www.w3.org/2000/svg";
const $ = (id) => document.getElementById(id);

function el(parent, tag, attrs = {}, text) {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (text !== undefined) e.textContent = text;
  parent.appendChild(e);
  return e;
}

// Builds the static part of the scene once, returns update(sample).
function buildScene(svg, head) {
  const g = head.geometry;
  svg.textContent = "";
  const beltY = 330, x0 = 250, x1 = 960;
  const kx = (x1 - x0) / (g.exit_m + 0.12);      // px per metre along the belt
  const ky = 500;                                  // px per metre of bottle height
  const X = (m) => x0 + m * kx;
  const bottleW = 30, bottleH = g.bottle_height_m * ky;
  const nozzleX = X(g.nozzle_m + g.sensor_window_m / 3);

  // Buffer tank
  const tk = { x: 40, y: 30, w: 120, h: 170 };
  el(svg, "text", { x: tk.x, y: tk.y - 10, fill: PAL.grey, "font-size": 12 }, "buffer tank");
  el(svg, "rect", { x: tk.x, y: tk.y, width: tk.w, height: tk.h, fill: "#fff", stroke: PAL.steel, "stroke-width": 2 });
  const tankLiquid = el(svg, "rect", { x: tk.x + 2, width: tk.w - 4, fill: PAL.teal, opacity: 0.8 });
  const spY = tk.y + tk.h - (g.tank_setpoint_m / g.tank_height_m) * tk.h;
  el(svg, "line", { x1: tk.x - 6, x2: tk.x + tk.w + 6, y1: spY, y2: spY, stroke: PAL.grey, "stroke-dasharray": "4 3" });
  el(svg, "text", { x: tk.x + tk.w - 4, y: spY - 4, fill: PAL.grey, "font-size": 11, "text-anchor": "end" }, "set point");
  const tankText = el(svg, "text", { x: tk.x, y: tk.y + tk.h + 18, "font-size": 12, fill: PAL.ink });
  const dryText = el(svg, "text", { x: tk.x, y: tk.y + tk.h + 34, "font-size": 12, fill: PAL.magenta, "font-weight": 600 });

  // Pipe, pump, valve, nozzle
  const pipeY = 120;
  el(svg, "polyline", { points: `${tk.x + tk.w},${pipeY} ${nozzleX},${pipeY} ${nozzleX},178`, fill: "none", stroke: PAL.steel, "stroke-width": 6 });
  const pumpX = tk.x + tk.w + 50;
  const pump = el(svg, "circle", { cx: pumpX, cy: pipeY, r: 14, fill: "#fff", stroke: PAL.steel, "stroke-width": 2 });
  const pumpText = el(svg, "text", { x: pumpX, y: pipeY - 22, "text-anchor": "middle", "font-size": 11, fill: PAL.ink });
  el(svg, "text", { x: pumpX, y: pipeY + 4, "text-anchor": "middle", "font-size": 11, fill: PAL.grey }, "P");
  const valve = el(svg, "polygon", {
    points: `${nozzleX - 10},140 ${nozzleX + 10},140 ${nozzleX - 10},160 ${nozzleX + 10},160`,
    stroke: PAL.ink, "stroke-width": 1.5,
  });
  el(svg, "text", { x: nozzleX + 16, y: 154, "font-size": 11, fill: PAL.grey }, "valve Y1");
  const stream = el(svg, "line", { x1: nozzleX, x2: nozzleX, y1: 180, stroke: PAL.teal, "stroke-width": 4 });

  // Belt
  el(svg, "rect", { x: x0 - 20, y: beltY, width: X(g.exit_m + 0.1) - x0 + 20, height: 10, rx: 5, fill: PAL.light, stroke: PAL.steel });
  const beltArrow = el(svg, "text", { x: x0 - 20, y: beltY + 52, "font-size": 12, fill: PAL.grey }, "conveyor M1");

  // Clamp cylinder V2 at the nozzle, reject cylinder V1 at the gate
  function cylinder(xRight, y, label) {
    el(svg, "rect", { x: xRight - 60, y: y - 9, width: 40, height: 18, fill: "#fff", stroke: PAL.violet, "stroke-width": 2 });
    const rod = el(svg, "rect", { x: xRight - 20, y: y - 3, height: 6, fill: PAL.violet });
    el(svg, "text", { x: xRight - 60, y: y - 14, "font-size": 11, fill: PAL.grey }, label);
    return rod;
  }
  const clampRod = cylinder(nozzleX - 24, 290, "clamp V2");
  const gateX = X(g.gate_m + g.sensor_window_m / 3);
  const ejectRod = cylinder(gateX - 24, 290, "reject V1");

  // Reject bin and good exit
  el(svg, "rect", { x: gateX - 40, y: 380, width: 80, height: 50, fill: "#fff", stroke: PAL.steel, "stroke-width": 2 });
  el(svg, "text", { x: gateX, y: 374, "text-anchor": "middle", "font-size": 11, fill: PAL.grey }, "reject bin");
  const binText = el(svg, "text", { x: gateX, y: 412, "text-anchor": "middle", "font-size": 18, fill: PAL.magenta });
  const exitX = X(g.exit_m);
  el(svg, "text", { x: exitX, y: 400, "text-anchor": "middle", "font-size": 11, fill: PAL.grey }, "good exit");
  const goodText = el(svg, "text", { x: exitX, y: 424, "text-anchor": "middle", "font-size": 18, fill: PAL.green });

  // Presence sensors: where they look, and a lamp with what the PLC receives
  const sensors = [
    ["s1_entry", 0, "S1"], ["s2_fill", g.nozzle_m, "S2"], ["s3_check", g.check_m, "S3"],
    ["s4_gate", g.gate_m, "S4"], ["s5_good", g.exit_m, "S5"],
  ].map(([key, m, name]) => {
    const x = X(m);
    el(svg, "line", { x1: x, x2: x, y1: beltY - 60, y2: beltY - 4, stroke: PAL.steel, "stroke-dasharray": "2 3" });
    const lamp = el(svg, "circle", { cx: x, cy: beltY + 22, r: 6, stroke: PAL.ink, "stroke-width": 1 });
    el(svg, "text", { x: x + 9, y: beltY + 26, "font-size": 11, fill: PAL.grey }, name);
    return [key, lamp];
  });
  const s6 = el(svg, "circle", { cx: gateX + 52, cy: 405, r: 6, stroke: PAL.ink, "stroke-width": 1 });
  el(svg, "text", { x: gateX + 61, y: 409, "font-size": 11, fill: PAL.grey }, "S6");
  sensors.push(["s6_reject", s6]);
  el(svg, "text", { x: X(g.check_m) + 8, y: beltY - 64, "font-size": 11, fill: PAL.grey }, "level check");

  // Bottle (drawn last, on top)
  const bottle = el(svg, "g");
  const liquid = el(bottle, "rect", { x: -bottleW / 2 + 2, width: bottleW - 4, fill: PAL.teal });
  el(bottle, "rect", { x: -bottleW / 2, y: -bottleH, width: bottleW, height: bottleH, fill: "none", stroke: PAL.ink, "stroke-width": 1.5, rx: 3 });
  el(bottle, "line", { x1: -bottleW / 2 - 4, x2: bottleW / 2 + 4, y1: -g.fill_setpoint_m * ky, y2: -g.fill_setpoint_m * ky, stroke: PAL.grey, "stroke-dasharray": "3 2" });

  // Lamps
  const lampRun = el(svg, "circle", { cx: 900, cy: 40, r: 10, stroke: PAL.ink });
  el(svg, "text", { x: 915, y: 44, "font-size": 12, fill: PAL.grey }, "run");
  const lampFault = el(svg, "circle", { cx: 900, cy: 70, r: 10, stroke: PAL.ink });
  el(svg, "text", { x: 915, y: 74, "font-size": 12, fill: PAL.grey }, "fault");

  return function update(s) {
    const lvl = Math.max(0, Math.min(1, s.tank_level_m / g.tank_height_m));
    tankLiquid.setAttribute("y", tk.y + tk.h - lvl * (tk.h - 2) - 1);
    tankLiquid.setAttribute("height", lvl * (tk.h - 2));
    tankText.textContent = `level ${(s.tank_level_m * 1000).toFixed(0)} mm`;
    dryText.textContent = s.tank_dry ? "RUN DRY" : "";
    pump.setAttribute("fill", s.pump_speed > 0 ? PAL.teal : "#fff");
    pump.setAttribute("fill-opacity", s.pump_speed > 0 ? 0.25 + 0.75 * s.pump_speed : 1);
    pumpText.textContent = `${(s.pump_speed * 100).toFixed(0)} %`;
    valve.setAttribute("fill", s.fill_valve ? PAL.teal : "#fff");

    const bx = X(s.bottle_pos_m);
    bottle.setAttribute("transform", `translate(${bx},${beltY})`);
    bottle.setAttribute("visibility", s.bottle_present ? "visible" : "hidden");
    const h = Math.max(0, Math.min(s.bottle_level_m, g.bottle_height_m)) * ky;
    liquid.setAttribute("y", -h);
    liquid.setAttribute("height", h);
    const under = s.bottle_present && Math.abs(bx - nozzleX) < bottleW / 2;
    stream.setAttribute("y2", under ? beltY - h : beltY);
    stream.setAttribute("visibility", s.fill_valve ? "visible" : "hidden");

    clampRod.setAttribute("width", 6 + (s.clamp_x_m / g.clamp_stroke_m) * 18);
    ejectRod.setAttribute("width", 6 + (s.eject_x_m / g.eject_stroke_m) * 18);
    beltArrow.textContent = s.conveyor_run ? "conveyor M1  >>>" : (s.motor_ok ? "conveyor M1" : "conveyor M1 (thermal trip)");

    for (const [key, lamp] of sensors) lamp.setAttribute("fill", s[key] ? PAL.yellow : "#fff");
    lampRun.setAttribute("fill", s.lamp_run ? PAL.green : "#fff");
    lampFault.setAttribute("fill", s.lamp_fault ? PAL.magenta : "#fff");
    binText.textContent = s.rejected;
    goodText.textContent = s.good;

    $("t").textContent = `${s.t_s.toFixed(1)} s`;
    $("good").textContent = s.good;
    $("rejected").textContent = s.rejected;
    $("mode").textContent = s.mode === null ? "in the PLC" : `${s.mode} / ${PHASES[s.phase] ?? s.phase}`;
    const faults = [...s.faults];
    if (!s.estop_ok) faults.push("emergency stop");
    $("faults").textContent = faults.length ? faults.join(", ") : "none";
    $("link").textContent = (s.link_up ? "up" : "DOWN") + (s.watchdog ? " / outputs cut" : " / ok");
    $("damage").textContent = `${(s.spilled_m * 1000).toFixed(1)} mm / ${(s.overflow_m3 * 1000).toFixed(2)} L`;
    $("pump").textContent = `${(s.pump_speed * 100).toFixed(1)} %`;
  };
}

function showHeader(head, live) {
  const src = $("source");
  if (live) {
    src.className = "live";
    src.textContent = "Live - simulator on this computer";
  } else {
    src.className = "replay";
    src.textContent = `Recording of ${head.recorded_utc}, commit ${head.commit} - not live`;
  }
  $("driver").textContent = `Driven by: ${head.driven_by}. Seed ${head.seed}${head.scenario ? ", " + head.scenario : ""}.`;
}

// --- live ---------------------------------------------------------------------

async function live() {
  const head = await (await fetch("header", { cache: "no-store" })).json();
  showHeader(head, true);
  const update = buildScene($("scene"), head);
  let next = 0, busy = false;
  setInterval(async () => {
    if (busy) return;
    busy = true;
    try {
      const r = await (await fetch(`samples?from=${next}`, { cache: "no-store" })).json();
      next = r.next;
      if (r.samples.length) update(r.samples[r.samples.length - 1]);
      $("source").className = "live";
      $("source").textContent = "Live - simulator on this computer";
    } catch (e) {
      $("source").className = "lost";
      $("source").textContent = "Simulator not answering";
    } finally {
      busy = false;
    }
  }, 100);
}

// --- replay of a recorded trace file ---------------------------------------------

function replay() {
  $("replay").classList.add("on");
  $("source").className = "replay";
  $("source").textContent = "Replay: choose a trace file (.jsonl)";
  let samples = [], i = 0, timer = null, update = null, head = null;
  const stop = () => { clearInterval(timer); timer = null; $("play").textContent = "Play"; };
  const show = () => { update(samples[i]); $("seek").value = i; };
  $("file").addEventListener("change", async (ev) => {
    const lines = (await ev.target.files[0].text()).split("\n").filter((x) => x.trim());
    head = JSON.parse(lines[0]);
    if (head.format !== "softplc-trace/1") { $("source").textContent = "Not a softplc trace file"; return; }
    samples = lines.slice(1).map((x) => JSON.parse(x));
    showHeader(head, false);
    update = buildScene($("scene"), head);
    i = 0; stop();
    $("seek").max = samples.length - 1;
    for (const id of ["play", "seek"]) $(id).disabled = false;
    show();
  });
  $("play").addEventListener("click", () => {
    if (timer) return stop();
    $("play").textContent = "Pause";
    timer = setInterval(() => {
      if (i >= samples.length - 1) return stop();
      i += 1; show();
    }, (head.sample_s * 1000) / Number($("speed").value));
  });
  $("speed").addEventListener("change", () => { if (timer) { stop(); $("play").click(); } });
  $("seek").addEventListener("input", () => { i = Number($("seek").value); show(); });
}

if (location.protocol === "file:" || new URLSearchParams(location.search).has("replay")) {
  replay();
} else {
  live().catch(() => replay());
}
