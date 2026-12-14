# Specification

This is the reference for what the project has to deliver and how I judge it.
It was fixed before any measurement. Changes after that date are listed as
amendments at the end, with the reason and the project that asked for them,
so nobody (me included) can move a target after seeing a result.

Three other projects build on this plant: `plc-drift-twin` (drift detection),
`ics-stealthy-attack-bench` (stealthy sensor attacks) and a later one on
LLM-written, formally checked PLC code. Section 9 lists what they depend on,
so a change here does not silently break them. This repository only provides
the connection points; detectors, attacks and verification stay in theirs.

## 1. Question

Can OpenPLC Runtime v4 on a Raspberry Pi 5 hold a 10 ms scan cycle steady
enough to drive a real line, with the stock kernel and with PREEMPT_RT, idle
and under load?

The demonstrator is a bottling line simulated on a PC and driven by the PLC
over Modbus TCP (virtual commissioning).

## 2. The simulated process

```
 Entry        Filling station             Check          Sorting
  S1 ──►  [clamp cylinder]  [fill valve]  ──►  check level  ──►  [reject cylinder] ──► S5 good bottles
          bottle in place   filling level      (independent        S4 bottle at gate   └─► S6 reject bin
                            sensor              sensor)
  ════════════════ conveyor M1 (on / off, thermal protection F1) ════════════════
  buffer tank + variable-speed pump + PI level loop upstream of the fill valve (amendment A1)
```

| Status | Part |
|---|---|
| Done (`plant/`, J1 core) | conveyor, clamp cylinder, fill valve, filling-level and check-level sensors, progressive drifts and normal disturbances, per-bottle features f1-f6 |
| Done (amendment A1) | buffer tank, pump, PI level loop, features t1-t2 |
| Done (J1) | sorting station (reject cylinder with end switches, S4-S6), discrete faults below, emergency stop and operator buttons, real-time Modbus server (`simulator.py`), live view (F11), sensor falsification hook (F15), watermark input (F17) |

Discrete faults, injectable on demand or from a seeded scenario:

| Fault | Expected PLC reaction |
|---|---|
| Sensor stuck at 0 or 1 | transition watchdog alarm |
| Cylinder jammed (end switch never reached) | alarm after the supervision timeout |
| Valve leak (level rises with the valve closed) | discrepancy alarm |
| Motor thermal trip | conveyor stop and alarm |
| Jam at the exit (S5 stays occupied) | line stop and alarm |
| Under-filled bottle | sent to the reject bin, no alarm (normal sorting) |
| Loss of communication with the process | fall-back to a safe state |

Operating modes follow a simplified GEMMA: stopped in initial state, automatic
run, stop at end of cycle, emergency stop, fault then restart after
acknowledgement.

## 3. Requirements

### Functional

| ID | Requirement | How it is checked |
|---|---|---|
| F1 | Fixed 10 ms step; a scenario replays identically from its seed | pytest: same seed, same trace (SHA-256 of the output) |
| F2 | The PLC program is specified as a Grafcet (IEC 60848) and written in Structured Text (IEC 61131-3) | step/transition correspondence table, reviewed line by line |
| F3 | 1000 bottles with 5 % under-filled: 0 good bottle rejected, 0 bad bottle accepted | campaign script against ground truth |
| F4 | Every injected fault raises its alarm within its timeout + 200 ms | one automatic scenario per fault |
| F5 | An alarm shows in the SCADA at most 1 s after the PLC alarm bit rises | cross-checked timestamps PLC / OPC UA / SCADA |
| F6 | Emergency stop: every actuator at 0 on the next scan (conveyor, valve, both cylinders, pump; only the fault lamp stays on) | scenario test |
| F7 | Loss of communication: safe state within 3 polling periods | test that kills the simulator's server |
| F8 | Alarms follow ISA-18.2 states (active unacked, active acked, cleared unacked) and are logged | history export compared with the scenario |
| F9 | `FB_TankPI` (ST) gives the same command as the Python reference `plant.tank.pi_scan` | STruC++ tests on the same inputs, tolerance 1e-6 |
| F10 | `FB_CycleFeatures` (ST) gives the same f1-f6 and t1-t2 as the Python reference | STruC++ tests on recorded traces |
| F11 | Live view of the line in a browser (bottles, filling, cylinders, tank level, faults, good/rejected counters), refreshed at least 10 times per second. It only reads: it cannot change the process. | same seed with the view on and off gives the same trace (SHA-256); the counters on screen equal those of the simulator |
| F12 | Online demo: a static page that replays a recorded run of the real bench, with one injected fault and its alarm. It says on screen that it is a recording, with its date and commit. | the page works with no server behind it; its final counters and alarm times equal those of the recorded file |
| F13 | The slow drifts of `plant.drift` can be injected in the real-time simulator, from the same `LineSpec` as the batch generator | driven by the Python reference sequence, the real-time run gives the same per-bottle features as the batch run for the same seed |
| F14 | An OPC UA account that can read every process value and write none | a write attempt on each writable node is refused |
| F15 | Sensor falsification hook and 100 ms traces, off by default. Details below. | hook off, and hook on returning its inputs unchanged: both bit-identical (SHA-256); known offset; known ramp; replay of a recorded segment, sample for sample; the three sensors forged in the same scan |
| F16 | A recorded sequence of PLC inputs can be replayed on any ST program that uses the same register map, and its outputs are recorded | the reference program replayed on its own recorded inputs gives its recorded outputs, with STruC++ and on OpenPLC |
| F17 | Optional signal added to the pump command, off by default, for physical watermarking. Details below. | signal absent, and signal present but zero: both bit-identical (SHA-256); known signal: pump command = PI output + signal, clamped to [0, 1]; `pi_scan` and `FB_TankPI` unchanged (F9 still holds) |

**F15 in detail**

- The hook is called once per 10 ms scan, before any PLC computation, with the
  three measured values together: filling level, check level, tank level.
- It receives the time, the true readings (with their normal noise) and the
  commands in force during the scan that just ended (valve, conveyor, clamp,
  pump). It never sees the commands the PLC is about to compute, so an attacker
  cannot know the future. It may keep a state of its own.
- It works on N lines at once, with different parameters per line.
- It returns the values the PLC receives. The physics keeps the true ones.
- Traces are instantaneous samples every 100 ms: true and received readings,
  commands, sequence phase, and the real damage (true bottle level, cumulated
  overflow, tank-dry flag). A replay attack records its own 10 ms samples: a
  100 ms trace played back at 10 ms would be a staircase.
- Per bottle: true final level and accepted / rejected decision. Like the tank,
  these columns only exist when the option is on, so `COLUMNS` never changes.

**F17 in detail**

The signal is added after the whole PI block, then the sum is clamped to [0, 1].
The PI and its anti-windup do not know about it, which keeps the Python
reference and the ST block as they are. The traces record the signal that was
asked for and the pump command that was applied, since the clamp can cut it.

### Measurement

| ID | Requirement |
|---|---|
| M1 | Three levels: cyclictest (kernel latency), the OpenPLC scan instrumented with a `CLOCK_MONOTONIC` timestamp per scan start, end-to-end sensor-to-actuator latency. The runtime's own per-task statistics (min/max) cross-check the instrumentation. |
| M2 | At least 2 kernels × 3 loads: **C0** idle; **C1** stress-ng CPU + memory; **C2** C1 + disk I/O + iperf3 on the PLC link. Bonus: RT with `isolcpus` and IRQ affinity. |
| M3 | At least 1 h per configuration (360 000 scans at 10 ms), plus one 8 h run on the main configuration. Published statistics: min, mean, standard deviation, p99, p99.9, max. |
| M4 | CPU governor set to `performance`; temperature and frequency logged during every run (`pi/collect_system_info.sh` before and after). |
| M5 | Modbus response time measured twice: client side (PC, 10 000 requests) and server side (tcpdump on the Pi). **Only on a direct Ethernet cable**; every report carries its `link` field. |
| M6 | End-to-end latency must fall inside bounds computed beforehand (section 6). A value outside the bounds is a bug or a wrong assumption, not a result. |
| M7 | Raw data and scripts are in the repository; every figure is regenerated by one command. |

## 4. Architecture

```
┌──────────────────────────── PC ─────────────────────────────┐
│  Process simulator (Python, softplc_lab.plant, 10 ms step)  │
│   └─ Modbus TCP server, configurable port                   │
│  Fault injector (CLI + TOML scenarios)                      │
│  SCADA FUXA (synoptic, alarms, history) ── OPC UA client    │
│  Measurement and analysis scripts                           │
└──────────────────────────────┬──────────────────────────────┘
        J0-J4: home Wi-Fi   |   from J5: direct Ethernet cable
┌──────────────────────────────┴───────── Raspberry Pi 5 ─────┐
│  Raspberry Pi OS Lite 64-bit, on its own boot medium        │
│  OpenPLC Runtime v4.4.1 (source build, pinned fe0ccce)      │
│   ├─ Modbus master plugin: polls the simulator              │
│   ├─ Modbus slave plugin :502  (probe, measurements)        │
│   └─ OPC UA plugin :4840       (SCADA)                      │
│  cyclictest, stress-ng, iperf3, tcpdump                     │
│  Kernels: stock | PREEMPT_RT                                │
└─────────────────────────────────────────────────────────────┘
```

The live view (F11) and the online demo (F12) share one drawing code and one
recording format. Live, it is fed by the simulator; online, by a recorded
file. That format is the 100 ms trace of F15, so a drift, an attack or a
counterexample recorded by another project can be shown with the same page. Neither replaces the SCADA: the view shows the physical process, FUXA
shows what an operator gets from the PLC. The screen always states what drives
the line: the Python reference sequence (J1, no PLC yet) or OpenPLC (from J2).

The bench itself is never exposed to the Internet. The view is switched off
during the J5 to J7 measurements.

The simulator's port is configurable so that `ics-stealthy-attack-bench` can
put its Modbus proxy between the PLC and the plant. Attacks are only ever run
against this simulated bench.

Replay (F16) works in two ways, because Modbus polling is not synchronous
with the scan. With STruC++ the inputs are applied scan by scan, which is
exact. On OpenPLC the replay program holds each input step until the PLC
acknowledges it through a step counter: the order of events is exact, the
timing is not, so a counterexample that depends on exact timing is only
replayed with STruC++.

## 5. Technical choices

| Topic | Choice | Rejected, and why |
|---|---|---|
| Soft-PLC | OpenPLC Runtime **v4.4.1**, source build, pinned commit, with OpenPLC Editor 4.4.1 (same version on both sides) | OpenPLC v3: archived in April 2026 with an end-of-life notice. CODESYS Control for Raspberry Pi: paid licence, 2 h demo, closed source, cannot be instrumented. |
| ST toolchain | STruC++ 1.0.0 (the version OpenPLC Editor 4.4.1 ships), which also runs ST unit tests without a PLC (CI); projects built and uploaded with `openplc-cli` | testing the program only on the target: no regression tests at every push |
| Modbus direction | the PLC is the master and polls the simulator | simulator writing into the PLC: easier to measure, but not how a line is wired (a PLC polls its remote I/O) |
| Modbus library | pymodbus 3.11.2, the version the OpenPLC v4.4.1 plugins pin | 3.12+: datastore rewrite in progress |
| Plant physics | one numpy model advancing N lines per scan, exact zero-order-hold updates | Euler: the cylinder time constant (about 2 ms) is shorter than the 10 ms step and Euler diverges |
| Live view and online demo | one HTML page with inline SVG, no framework, hosted as static files | remote access to the running bench: exposes the Pi and breaks as soon as it is switched off; 3D: weeks of work that show nothing more about the control |
| SCADA | FUXA (open source, web, Modbus and OPC UA, alarms, history) | Node-RED Dashboard: not read as a SCADA; home-made: weeks to redo alarm handling worse |
| OPC UA | OpenPLC v4 OPC UA plugin; a Python asyncua gateway only if the plugin falls short | open62541 in C: speed not needed, OPC UA serves supervision, not the control loop |
| Alarm logic | in the PLC (alarm bits), display and acknowledgement in the SCADA | alarms computed in the SCADA: an alarm must not depend on the supervision PC |
| RT kernel | PREEMPT_RT (mainline since Linux 6.12), built from the Raspberry Pi kernel tree | Xenomai: OpenPLC would have to be ported to its API |
| Main cycle | 10 ms; bonus sweep 1 / 5 / 10 ms | 100 ms: too loose to show anything |
| Pi system | Raspberry Pi OS Lite on a dedicated USB key or microSD | the Pi's existing system: rolling distribution (not reproducible) and used by other projects |

Licences: OpenPLC Runtime is GPL-3.0 and is cloned, not vendored; the J5
instrumentation patch will be published under GPL-3.0 as a separate `.patch`
file. Everything else in this repository is MIT. FUXA (MIT), pymodbus (BSD),
asyncua (LGPL), rt-tests (GPL), STruC++ (GPL, runtime library exception) are
used unmodified and credited in the README.

## 6. Test plan

**Automatic, at every push (CI):** pytest on the plant (hand-computed values
in the tests), the probe against a fake PLC, seeded replay; ST unit tests with
STruC++; in each suite one deliberately wrong expected value that must make
the suite fail.

**Software-in-the-loop scenarios** (simulator + PLC): one per fault (F4), the
1000-bottle campaign (F3), emergency stop (F6), loss of communication (F7).

**Bounds for M6**, fixed before measuring. With `T_s` the effective polling
period of the Modbus master, `T_c` the scan period and `r` the network round
trip:

- minimum ≈ r;
- maximum ≈ 2·T_s + T_c + r (an input can wait up to T_s before it is read,
  up to T_c before it is processed, up to T_s before the output is written).

Note on `T_s`: the OpenPLC v4 master plugin sleeps for a fixed time after its
own work, so its effective period is the configured period plus the time of
one polling round. I measure that time and use the measured value in the
bound.

## 7. Success criteria

| Criterion | Threshold |
|---|---|
| Functional | F1 to F17 green, on 3 consecutive runs of the scenario suite |
| Sorting | 0 error on 1000 bottles |
| Measurements | M2 matrix complete (at least 6 configurations of at least 1 h), every figure regenerated by a script |
| Consistency | 100 % of end-to-end latencies inside the M6 bounds |
| Verdict | acceptance criterion **fixed before measuring**: max jitter ≤ 10 % of the period (1 ms at 10 ms), over 1 h under load C2. The README states which configuration passes and which does not. |

The verdict criterion is deliberately neutral: the project succeeds if the
conclusion is backed by the data, whichever kernel comes out ahead.

## 8. Known limits

- The online demo is a recording, not a live plant. Nobody can drive it.
- A soft-PLC on Linux is not a safety PLC (no SIL or PL rating). The
  emergency stop is simulated; on a real machine it goes through a hard-wired
  safety relay.
- A maximum observed over 1 h or 8 h is the worst case seen, not a
  guaranteed worst case.
- The simulator runs on a desktop OS. Its own step jitter is logged and taken
  out of the end-to-end analysis; it does not affect the scan measurement on
  the Pi.
- The PC changes before J5 (the first one has no RJ45 port). The PC used is
  recorded with every measurement.
- On a USB key, the disk part of load C2 stresses a USB flash device, slower
  than an SD card. The boot device is recorded with every measurement.

## 9. Contracts with the projects that reuse the plant

| What | Who depends on it | Rule |
|---|---|---|
| `softplc_lab.plant` API and output columns | plc-drift-twin, ics-stealthy-attack-bench | every amendment is off by default; with it off, outputs stay bit-identical (SHA-256 of every column checked before and after) |
| commit `5d9b001` | plc-drift-twin CI (pinned) | never rewritten; later commits keep its outputs |
| Modbus register map | the simulator, the PLC program, the attack proxy | written once in `docs/IO_MAP.md` at J1, then changed only by appending registers |
| seeded scenarios | every project that reuses the plant | a seed always gives the same scenario; reserved seed ranges are listed in `docs/IO_MAP.md` |

What each project plugs into:

| Project | Connection points |
|---|---|
| plc-drift-twin | F10 (per-bottle features computed in the PLC), F13 (drifts in real time), F14 (read-only access), the jitter bench (M1) |
| ics-stealthy-attack-bench | A1 (tank and PI loop), F15 (falsification hook, traces), F17 (watermark input), configurable simulator port for its Modbus proxy |
| LLM-written PLC code | the production Grafcet and its ST as hand-written reference, the register map, F16 (replay on another program) |

The third project has no specification yet. F16 is kept to the minimum on
purpose and may be amended once that specification exists.

## 10. Milestones

| Milestone | Content |
|---|---|
| J0 | bench bring-up: probe, heartbeat program, pinned OpenPLC install, CI (PC side done; Pi side to run) |
| J1 | plant core (done) + sorting station, discrete faults, emergency stop, real-time Modbus server, `docs/IO_MAP.md`, live view (F11), real-time drifts (F13), falsification hook and traces (F15, after the sorting station), watermark input (F17) |
| J2 | production Grafcet in ST, `FB_TankPI` (F9), `FB_CycleFeatures` (F10), the line runs, replay (F16) |
| J3 | GEMMA, watchdogs, every fault detected in time (F4, F6, F7) |
| J4 | OPC UA with the read-only account (F14), FUXA synoptic, ISA-18.2 alarms, history, tank level trend and high/low alarms (F5, F8) |
| J5 | direct Ethernet cable: liquid in flight measured again, link watchdog value (A9), 1000-bottle campaign (F3), recording of the run used by the online demo and demo video (A10); measurements on the stock kernel (M1-M6) |
| J6 | PREEMPT_RT, same matrix, verdict |
| J7 | external GPIO measurement with a logic analyser (about 25 € of hardware) |
| J8 | publication, online demo published (F12) |

## Amendments

| ID | Date | Asked by | Change | Status |
|---|---|---|---|---|
| A1 | 2026-11-16 | ics-stealthy-attack-bench, plc-drift-twin | buffer tank, variable-speed pump, PI level loop, features t1-t2, three Modbus signals (tank level, pump command, level set point). Details in `docs/PROCESS.md`. | done (`6a75a01`) |
| A2 | 2026-11-30 | ics-stealthy-attack-bench | hook to falsify sensor readings in the simulator, and traces sampled every 100 ms | done at J1 (`plant/falsify.py`), off by default like A1 |
| A3 | 2026-12-11 | me | live view of the process in a browser (F11), at J1 instead of waiting for the J4 SCADA | done at J1 (`view.py`, `viewer/`) |
| A4 | 2026-12-11 | me | online demo that replays a recorded run (F12); recorded at J4, published at J8 because nothing goes public earlier | accepted; recording moved to J5 (A10), publication at J8 |
| A5 | 2026-12-11 | plc-drift-twin, LLM-written PLC code | real-time drifts (F13), read-only OPC UA account (F14), replay of recorded inputs on another ST program (F16) | accepted, to do at J1 (F13), J2 (F16) and J4 (F14) |
| A6 | 2026-12-11 | ics-stealthy-attack-bench | F15 made precise before being coded (one call per scan with the three sensors, commands in force, state, per-line parameters, damage ground truth); watermark input on the pump command (F17) | done at J1 (F15 in `plant/falsify.py`, F17 in `plant/watermark.py`) |
| A7 | 2026-12-11 | me | OpenPLC Runtime v4.3.2 -> v4.4.1 (fe0ccce) before the first install, to match OpenPLC Editor 4.4.1. Checked unchanged: pymodbus 3.11.2, the Modbus client keeping the last value, the relative sleep of the master. New: a dispatcher thread wakes the tasks, and finer scan statistics (wake latency, dispatch delay). | done |
| A8 | 2026-12-12 | me | 1000-bottle campaign (F3) moved from J2 to J5, on the Ethernet link. On the Wi-Fi bench the valve closes about 39 ms late and the overfill spreads by 2.0 mm (6.5 to 15.2 mm), more than the 4 mm tolerance allows; the in-flight value of the PLC program is set to the 11.1 mm measured there and measured again on the cable. | accepted |
| A9 | 2026-12-12 | me | F7 made measurable: on the Wi-Fi bench the link stalled for more than 0.5 s, and even on a cable the PLC normally sees `SIM_ALIVE` unchanged for 1 or 2 scans, so 3 polling periods would trip on healthy links. Both watchdogs (PLC on `SIM_ALIVE`, remote I/O on `PLC_ALIVE`) use 100 ms in software in the loop; the bench value is set at J5 on the cable to twice the longest normal gap measured there. F7 then reads: safe state within that timeout + 3 polling periods. New register `ALARMS` (`%QW2`) appended to the I/O map. | accepted |
| A10 | 2026-12-14 | me | Recording of the online demo run (F12) and the demo video moved from J4 to J5, on the Ethernet link. On the Wi-Fi bench a COMM_LOSS no fault caused stopped the line at 37.6 s of the demo attempt and the planned clamp jam never showed (`results/j4/demo_attempt_wifi*`); the run showed the link, not the line. | accepted |
