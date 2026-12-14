# The simulated process

This file describes what the simulator models and what the PLC program has to
do with it. The physics code is in `src/softplc_lab/plant/`; when this file
and the code disagree, the code is right and this file is out of date.

## Bottling line (since J0)

One bottle per process cycle: transfer in on the conveyor, clamp under the
nozzle with a pneumatic cylinder, fill until the filling-station level sensor
reads the recipe set point, settle, unclamp, transfer out, check the level
with an independent sensor. The sequence is all on/off. Details and
parameter values: `plant/params.py`.

## Sorting station (J1, from the original specification)

Off by default (`LineParams.sorting = None`), pass `SortingParams()` to add it.
With it off, every output column is bit-identical to the previous commit.

After the check sensor the conveyor brings the bottle to the gate. A bad
bottle is pushed into the reject bin by a second cylinder; a good one goes on
to the exit. One bottle is on the line at a time, so a cycle takes 6.8 s for a
good bottle and 7.5 s for a rejected one, against 5.4 s without the station
(noise-free).

**How the PLC decides.** It averages the check sensor over 30 scans and
compares it with *set point + in-flight liquid*, tolerance 4 mm. The in-flight
part is what still flows after the sensor has read the set point: 0.125 m/s x
(30 ms sensor lag + 20 ms valve closing) = 6.25 mm. It is larger than the
tolerance: compared with the bare set point, every good bottle would be
rejected.

**Where bad bottles come from.** Foam on the liquid lifts the reading of the
filling sensor, the valve closes early and the bottle ends up short by that
height (8 to 40 mm, `foam_prob` = 0 by default, 0.05 for campaign F3).

**What is simplified.**

- The pusher is assumed wide enough: the bottle still coasts a few centimetres
  after the gate sensor and the model does not let the cylinder miss it.
- The reject cylinder has no friction spread and no wear.
- Later bottles are not bit-identical to a run without the station: the belt
  starts with another residual speed, which can move the arrival by one scan
  and shift the sensor noise. The noise-free durations are the same.

## The live line (J1): what the PLC is wired to

`live.LiveLine` runs the same physics one scan at a time behind the signals of
`docs/IO_MAP.md`. `sequence.ReferenceSequence` is a PLC program in Python that
only sees those signals. Driven by it, the live line gives exactly the same
per-bottle features as the batch generator for the same seed (tests/test_live.py),
drifts included. That is requirement F13 on the simulation side.

### Discrete faults

| Fault | What the process does | What the PLC sees |
|---|---|---|
| `SENSOR_STUCK` | nothing wrong | one on/off input frozen at 0 or 1 |
| `CLAMP_JAM`, `EJECT_JAM` | the rod stays where it is | the end switch never comes |
| `VALVE_LEAK` | liquid flows with the valve closed (10 % of full flow: 12.5 mm/s) | the level rises while `FILL_VALVE` = 0 |
| `MOTOR_TRIP` | the belt coasts to a stop | `MOTOR_OK` = 0 |
| `EXIT_JAM` | the bottle cannot leave, the next one waits | `S5_GOOD` stays at 1 |

Faults are counted in whole 10 ms steps, like the operator presses.
Foam (under-filled bottles) belongs to the sorting station. Loss of
communication belongs to the Modbus server (next section). The emergency stop only opens its
contact: cutting the outputs is the PLC's job here (requirement F6). On a real
machine a hard-wired safety relay would do it.

At J2 the reference sequence reported any blocked step as one general fault
after 30 s. Since J3 it names each fault with its own alarm and delay, see
"Alarms and watchdogs (J3)".

### Link delay costs product

Each extra 10 ms between "level reached" and "valve closed" adds 0.125 m/s x
10 ms = 1.25 mm of liquid. A constant delay can be calibrated out through the
in-flight value; its variation cannot. The 4 mm tolerance is therefore also a
timing budget: plus or minus 32 ms around the calibrated delay, before any
sensor noise. With the simulated line, 30 ms of uncorrected delay still
passes and 40 ms rejects every good bottle.

So the polling period of the OpenPLC Modbus client matters for sorting (F3),
and the in-flight value has to be set again on the real bench at J2.

## The real-time simulator (J1)

`simulator.Simulator` puts the live line behind a Modbus TCP server, with the
addresses of `docs/IO_MAP.md`. It plays the remote I/O; the PLC polls it.

```bash
softplc-sim --scenario scenarios/run.toml --driver reference   # no PLC yet
softplc-sim --scenario scenarios/run.toml --host 0.0.0.0        # OpenPLC drives (J2)
```

- **One 10 ms step per period, in its own thread.** On Windows an asyncio
  timer woke up 8 ms late on average and 24 ms at worst over 200 periods
  (system tick 15.6 ms); `time.sleep` in a thread was 0.35 ms late on average,
  2.1 ms at worst. The server runs in a second thread with its own event loop.
  A late step is still a full 10 ms of simulated time: the plant never skips
  a step, the step thread catches up, and gives up catching up (resync) only
  past 100 ms of delay. The summary counts late steps and resyncs.
- **`SIM_ALIVE`** counts steps. **`PLC_ALIVE`** is watched: when it stands
  still longer than the watchdog delay (0.5 s by default), every output falls
  to 0 whatever the coils say, as a real remote I/O module does when its
  master goes silent. It comes back as soon as the counter moves.
- **Communication loss** (`kind = "comm_loss"` in a scenario) shuts the server
  down for a time window: the PLC gets no answer at all, as with a pulled
  cable. The plant keeps running.
- **Scenarios** are TOML files: seed (it must sit in a range of
  `docs/IO_MAP.md`), duration, drift (same fields as `LineSpec`), operator
  presses (`start`, `stop`, `ack`, `estop`, with a hold time) and faults.
  Times are counted in whole steps: 0.1 + 0.2 is not 0.3 in floating point,
  and a button held one step too long is a different run.
- `--driver reference` runs `ReferenceSequence` in the same process and also
  fills the output tables, so a probe or a viewer sees the same picture as
  with OpenPLC. With `running_at_start = true` it starts like a batch run, and
  the real-time simulator gives the batch features bit for bit, drifts
  included (F13, tests/test_simulator.py).

## Traces and the live view (J1, F11)

```bash
softplc-sim --scenario scenarios/faults_tour.toml --driver reference --view --trace results/j1/faults_tour.jsonl
# then open http://127.0.0.1:8080/
```

Every 100 ms the simulator takes one sample (`trace.py`): what the PLC
received, what the actuators got, the ground truth the PLC never sees
(bottle position and level, rods, tank level) and the damage (liquid spilled
outside a bottle, tank overflow, tank run dry). The first line of a trace
file is a header with the seed, the geometry, the commit (`-dirty` when the
working tree had changes) and the date. The SHA-256 of the samples, header
excluded, is the fingerprint of a run.

The view is a page served on 127.0.0.1 that polls the latest samples every
100 ms, so it refreshes 10 times per second (measured in the browser: 10.0).
The server has GET routes only and no handle on the process. A test runs the
same scenario with a client polling the view as fast as it can and trying
POST, PUT and DELETE: the fingerprint is the same as without the view, and
every write gets 405 (method not allowed).

Opened with `?replay` or from a file, the same page plays a recorded trace
with no server behind it and says on screen that it is a recording, with its
date and commit. That is the base of the online demo (F12).

Known simplification: liquid spilled outside a bottle is not drawn from the
tank. The batch never opens the valve without a bottle, so its numbers do
not change; the live trace counts the spill as damage.

## Sensor falsification hook (J1, F15)

`plant/falsify.py`. Off by default. A hook is any callable that takes a
`SensorView` and returns `Readings`:

```python
from softplc_lab.plant import simulate, falsify
res = simulate(specs, params, sensor_hook=falsify.Offset("level_check", 0.005), trace=True)
```

- It is called once per 10 ms scan, after the physics and before any PLC
  computation, with the three measured values of every line at once
  (`level_fill`, `level_check`, `level_tank`, noise included), the time, and
  the commands in force during the scan that just ended. It never sees what
  the PLC is about to decide. It returns what the PLC receives; the physics
  keeps the true values. The same hook plugs into the batch engine (N lines)
  and into the live line (`Simulator(sensor_hook=...)`).
- To make that one call possible, the batch engine now reads the tank sensor
  next to the two level sensors instead of inside the level loop. The order of
  the random draws does not change: every batch output is bit-identical to
  before (the plant tests check the frozen SHA-256).
- The noise-free filling level that times the true fill (`true_fill`) is
  ground truth, so the hook never touches it.
- A hook needs the sorting station: the per-bottle truth of F15 is its
  `true_level_m` and `s2_rejected` columns.
- `simulate(..., trace=True)` adds 100 ms samples (shape lines x samples, NaN
  once a line is done): readings received, commands, phase, true bottle level,
  tank overflow since the start, tank dry. With a hook, the true readings come
  as extra `*_true` columns, in the batch and in the live traces alike.
- Reference hooks: `Identity`, `Offset` (one value or one per line), `Ramp`,
  `Replay` (records its own 10 ms samples and plays them back), `Chain`.

Checked in tests/test_falsify.py: identity hook bit-identical to no hook
(a 1 nm offset is enough to change the fingerprint), 5 mm on the check sensor
rejects every good bottle while their true level does not move, a known ramp
to 1e-12 m, a replay equal sample for sample, the three sensors forged in the
same scan, per-line offsets that leave the other line untouched, and the
commands the hook sees equal to those applied in the same scan.

## Watermark input on the pump command (J1, F17)

`plant/watermark.py`. Off by default. A signal is any callable that takes the
scan time (one value per line, the same clock as the F15 hook) and returns one
value per line, or one value for all of them:

```python
from softplc_lab.plant import simulate, watermark
res = simulate(specs, params, pump_signal=watermark.Gaussian(0.05, seed=7), trace=True)
```

- The signal is added after the whole PI block, then the sum is clamped to
  [0, 1]. `tank.pi_scan` (the reference of FB_TankPI) is not changed and its
  integral never sees the signal: it is a defender's input on top of the PLC,
  not a change to the loop.
- In the batch engine the traces gain three columns when a signal is set:
  `pump_pi` (PI output of the scan), `pump_signal` (asked for) and `pump_cmd`
  (sent, after the clamp, which can cut the signal). In the live line the
  reference sequence takes the same signal (`Simulator(driver="reference",
  pump_signal=...)`) and the trace adds `pump_signal`; the command sent is the
  existing `pump_speed`. With OpenPLC the signal would have to live in the ST
  program, so the simulator refuses it with the `plc` driver.
- Reference signals: `Zero`, `Table` (a known sequence, one value per scan,
  optionally one column per line) and `Gaussian` (white, per-line sigma and
  seed, on a random stream of its own so that no other draw of the plant
  moves).

Checked in tests/test_watermark.py: signal absent and zero signal
bit-identical in the batch and in the live simulator (a 1e-9 signal is enough
to change the fingerprint), a known sequence 0.3, -0.2, 1.5 gives the pump
commands 0.3, 0.0, 1.0 by hand in both engines, and over a whole run on two
lines every sample obeys `pump_cmd = clamp(pump_pi + pump_signal, 0, 1)`, with
the clamp cutting more than a fifth of the samples on the 0.5 line. The PI
tests of F9 run unchanged.

## FB_TankPI in Structured Text (J2, F9)

`plc/production/pous/function-blocks/FB_TankPI.st`. The same operations in the
same order as `plant.tank.pi_scan`, all in LREAL (IEEE double, like numpy):
error, candidate integral, anti-windup by conditional integration, clamp to
[0, 1]. The integral starts at `ti * init_cmd / kp`, so that the first command
at zero error is `init_cmd`, and `reset` starts it again the same way.

Checked with STruC++ 1.0.0:

- `plc/production/tests/test_tank_pi.st`, by hand: a 1 cm error gives
  0.350175 (the same hand value as the Python test), high and low saturation
  freeze the integral, the initial command and the reset.
- `plc/production/tests/test_tank_pi_vectors.st`, generated by
  `tools/gen_st_vectors.py`: 2000 scans of tank readings that the PLC really
  received in a noisy batch run with a strong pump watermark, then 600 scans of
  0.2 m steps with a non-zero initial command, which saturate the PI at 1 and
  at 0. The ST command and integral equal `pi_scan` to the last bit (gap
  exactly 0, F9 asks for 1e-6).
- The CI requires two failures: a hand value moved by 0.001, and the block
  with its anti-windup removed, which the vectors catch (command gap 0.011,
  integral gap 0.2).

While writing these tests I found that STruC++ 1.0.0 ignores assertions
nested in `FOR` or `IF`: a minimal test with a false `ASSERT_NEAR` inside a
loop passes. The first version of the vectors relied on that and only the
final check after the loop caught the broken block. The loops now collect the
worst gap and assert after the loop, and `tests/test_st_files.py` rejects any
nested assertion in the ST test files.

## FB_CycleFeatures in Structured Text (J2, F10)

`plc/production/pous/function-blocks/FB_CycleFeatures.st`. It measures and
does not decide: the Grafcet tells it, on every scan of the running line, the
active phase, whether that phase ends on this scan, whether the bottle leaves
the line, and whether the line restarts after a stop. From that and the
levels it computes f1-f6, t1, t2 and the check level with the same operations
in the same order as `ReferenceSequence` (`_level_loop`, `_sequence`,
`_finish`). Python marks a missing value with NaN; the block gives
`f4_valid` (5 fill points or more) and `settle_valid` (2 settle points or
more) instead.

A restart after a stop marks the bottle `interrupted` and clears the settle and
check statistics, as the reference does. The fill sums are not cleared, in the
reference either: the durations of an interrupted bottle mean nothing anyway.

Checked with STruC++ 1.0.0:

- `plc/production/tests/test_cycle_features.st`, by hand: one clean bottle
  (f1 0.03 s, f2 0.02 s, f3 0.2 s, slope 0.002 m/s on a straight fill,
  settled level alternating +-1 mm on 25 points: f6 = sqrt(1.04e-6), f5 =
  -0.00296 m), a bottle with too few points for f4, f5 and f6, and a stop in
  the middle of the settle that restarts its statistics.
- `plc/production/tests/test_cycle_features_vectors.st`, generated by
  `tools/gen_st_vectors.py`: 95 s of the live simulator driven by the Python
  reference, with every level rounded to the Modbus count the PLC receives,
  two emergency stops in the middle of a bottle and one stop button. 8400
  scans, 12 bottles. One stopped bottle restarts from the clamp and is
  already full (f3 = 0.01 s), the other loses its settle statistics (f5 and
  f6 not valid). The test chains FB_TankPI and FB_CycleFeatures as the PLC
  program will. All features equal the reference to the last bit (gap
  exactly 0) and the validity flags agree.
- Three broken versions of the block fail the vectors (checked locally): the
  settle statistics not cleared on restart, the deviation divided by n
  instead of n - 1, and the slope fit starting one scan early. The CI keeps
  the second one, plus a hand value moved by 1e-5.

## Production program in Structured Text (J2)

`plc/production/`. `ProductionMain` only maps the registers of
`docs/IO_MAP.md` onto located variables and counts its scans on `PLC_ALIVE`;
everything else is in `FB_ProductionLine`, which takes and gives the raw
register values. It is the Python reference sequence (`sequence.py`) written
again in ST, with `FB_TankPI` for the tank and `FB_CycleFeatures` for the
measurements, and the same simplified GEMMA: STOPPED at power-up, RUNNING on
a rising edge of start, STOPPING on the stop button (the bottle on the line
finishes), FAULT on the emergency stop, the thermal relay or a step blocked
for `phase_timeout_scans` (30 s), then STOPPED after acknowledgement. That was
J2: one general fault for any blocked step. J3 replaced it with named alarms,
each with its own delay, see "Alarms and watchdogs (J3)".

Step and transition table (F2). The actions hold while the step is active and
the line is in RUNNING or STOPPING; in STOPPED and FAULT every output is 0
except the fault lamp in FAULT.

| Step | Actions | Transition | Next |
|---|---|---|---|
| 0 TRANSFER_IN | conveyor | `S2_FILL` | 1 |
| 1 CLAMP | clamp out | `CLAMP_EXTENDED` | 2 |
| 2 FILL | clamp out, valve open | fill level >= set point | 3 |
| 3 SETTLE | clamp out | 50 scans | 4 |
| 4 UNCLAMP | - | `CLAMP_RETRACTED` | 5 |
| 5 TRANSFER_OUT | conveyor | `S3_CHECK` | 6 |
| 6 CHECK | - | 30 scans, then reject if the mean check level is more than 4 mm from set point + in-flight liquid | 7 |
| 7 TO_GATE | conveyor | `S4_GATE` | 8 if rejected, else 10 |
| 8 EJECT | ejector out | `EJECT_EXTENDED` | 9 |
| 9 EJECT_BACK | - | `EJECT_RETRACTED` (bottle rejected) | 0 |
| 10 TO_EXIT | conveyor | `S5_GOOD` (bottle good) | 0 |

The pump runs in RUNNING and STOPPING. A restart after a stop in the middle
of a bottle goes back to step 1 if the clamp had the bottle (steps 1-3), else
to the same step; the bottle is marked interrupted.

The pump register is `round(command / 1e-4)`. STruC++ rounds a half away
from zero and Python's `round` to the even neighbour, so the block corrects
the halves: the register on the wire is the same as the reference's.

Checked with STruC++ 1.0.0:

- `plc/production/tests/test_production_line.st`, by hand: power-up, start
  edge, pump register 3502 for a tank 1 cm low, the clamp, fill and settle
  steps, the emergency stop (every actuator off on the same scan, ack refused
  while it is pressed, restart only on a new start edge, from the clamp) and a
  blocked step.
- `plc/production/tests/test_production_line_vectors.st`, generated by
  `tools/gen_st_vectors.py`: two runs of the live simulator driven by the
  Python reference, recorded as the PLC sees them (input bits and registers,
  output bits and the pump register). Production with 30 % foaming bottles
  and a stop (5000 scans, 3 good, 3 rejected), and stops and faults: an
  emergency stop in the middle of a bottle, a thermal trip and a jammed clamp,
  with the blocked-step timeout shortened to 3 s (4200 scans). The ST outputs
  equal the reference on every scan.
- Four broken versions fail the vectors (checked locally), each in the run
  that exercises it: a restart that does not clamp again, no blocked-step
  timeout, a reject tolerance ten times too wide, and a stop button that does
  nothing. The CI keeps the first one, plus a hand value moved by one count.

These two runs were the first use of replay (F16); the tool below makes it
general.

## Recording and replay of the register map (J2, F16)

`src/softplc_lab/replay.py`, command `softplc-replay`.

- `softplc-replay record --scenario ... --seconds ... [--in-flight M] --out F`
  runs the live simulator driven by the Python reference sequence and writes,
  for every scan, the registers of `docs/IO_MAP.md` as they are on the wire
  (format `softplc-io/1`: one JSON header line, then `scan, ix, iw0-iw3, qx,
  qw0-qw1`, bit i of `ix`/`qx` being Modbus address i). The reference sees the
  levels rounded to their counts, as a PLC does. `--in-flight` sets the liquid
  in flight of the sort decision to the bench value of the program under
  test; the plant is unchanged.
- `softplc-replay st --recording F --program NAME sources...` compiles any ST
  program with STruC++, links it with a generated C++ driver and runs one scan
  per row. The driver does not know the program: it writes the inputs and
  reads the outputs through the program's located-variable table
  (`locatedVars`, the descriptors OpenPLC itself binds to its I/O image), so
  any program on the same register map can be replayed. It reports the
  number of scans whose outputs differ and the first one.

Check (F16, STruC++ side): `scenarios/replay_f16.toml` (seed 1400, 60 s: an
emergency stop while a bottle fills, a thermal trip, the stop button, each
followed by a restart), recorded with the 11.1 mm of `ProductionMain`:
6000 scans, 1 good bottle, 5 rejected
(`results/j2/replay_f16_reference.csv`). Replayed on `ProductionMain`, every
output equals the recording on every scan. Checked locally that the replay is
not blind: the same scenario recorded with 6.25 mm differs on 4142 scans, a
program whose restart forgets the clamp differs from scan 1151 on, and one
whose stop button does nothing from scan 4314 on. The CI records again on
Linux, checks that the file is byte for byte the committed one, replays it,
and requires the restart mutant to fail.

### Replay on OpenPLC

On OpenPLC the Modbus master polls each table on its own cycle, not in step
with the scan, so the program cannot simply run free. `gate_program` wraps
any PROGRAM of the register map so that its body runs once per new replay
step: the PC writes the step number in `%IW4`, the PLC copies it to `%QW2`
after the scan that used it. These two registers are appended after the map
for the replay only; `docs/IO_MAP.md` does not change. Replayed with
STruC++, the gated `ProductionMain` gives the 6000 recorded scans, so the
wrapper changes nothing but the pace.

`softplc-replay openplc-project` writes the OpenPLC project (function blocks,
gated program, remote device with the two extra registers) to upload with
`tools/upload_plc.ps1`; `softplc-replay openplc` serves the registers and, for
each recorded scan: sets the inputs, waits 50 ms so the master has read both
input tables, changes the step, waits for the acknowledgement, waits 50 ms
so the coils of that scan have been written, then reads the outputs. A fresh
upload starts the program from its initial state; a second replay needs a new
upload.

First replay on the Pi (2026-12-12, same Wi-Fi bench): the first 1500 scans of
`replay_f16_reference.csv` (start, emergency stop during a fill, ack, restart
from the clamp; 327 scans with the valve open, 150 with the fault lamp).
Every output of every step equals the recording
(`results/j2/replay_f16_openplc_1500.csv`). It took 15 minutes, about 0.6 s per
step; the OpenPLC log shows 30 failed connection attempts and a few requests
retried during the run, which the handshake absorbs: a step only counts once
its acknowledgement is back. The order of events is exact, the timing is not,
as the specification says: a sequence that depends on exact timing is
replayed with STruC++.

## First run on OpenPLC (J2, 2026-12-12)

The production program was built and uploaded with `openplc-cli` (OpenPLC
Editor 4.4.1) to the runtime on the Pi. Its Modbus master polls the simulator
through the remote device `plc/production/devices/remote/simulator.json`,
written by `tools/make_remote_device.py` from `io_map.py`: one I/O group per
Modbus table, polled every 10 ms. The editor maps each group onto consecutive
IEC addresses from its first point; the first free ones of a fresh project are
exactly those of `docs/IO_MAP.md`. The build log confirms the image sizes:
15 input bits, 6 output bits, 4 input words, 2 output words.

Bench: PC and Pi on the same Wi-Fi (a phone hotspot), PC as Modbus server on
port 5020, scenario `scenarios/openplc_first_run.toml` (seed 1300, 120 s,
no foam). Results in `results/j2/`.

- First attempt, without acknowledgement in the scenario: the PLC stayed in
  FAULT. Before its Modbus master has read the simulator once, every input is
  0, the normally closed emergency stop and thermal contacts included, so the
  program goes to FAULT and waits for an acknowledgement. That is the
  intended behaviour; the scenario now acknowledges at 5 s and starts at 6 s.
- Second run: OpenPLC drives the line. 14 bottles in 120 s, 2 good and 12
  rejected, although none was under-filled. Measured on the 15 bottles that
  reached the check station, the liquid overshoots the set point by 11.1 mm
  on average (standard deviation 2.0 mm, from 6.5 to 15.2 mm), against the
  6.25 mm of liquid in flight the sort decision assumes. The extra 4.9 mm is
  about 39 ms of delay between the level crossing the set point and the valve
  closing (1.25 mm per 10 ms): polling of the input, the PLC scan, polling of
  the output, all over Wi-Fi.

So the J1 warning holds: the in-flight value must be measured on the bench.
On this Wi-Fi link the spread alone (2.0 mm, range 8.7 mm) already exceeds
the 4 mm tolerance, so recalibrating the mean is not enough for F3 here.

Decision (amendment A8): the program's in-flight value is set to the 11.1 mm
measured here (`IN_FLIGHT_M` in `ProductionMain`, the Python reference keeps
the 6.25 mm of the plant alone), and the F3 campaign waits for the Ethernet
link (J5), where it is measured again. Applied to the check levels of this
same run, 11.1 mm would have rejected 1 bottle of 15 (6.5 mm, 4.6 mm under
the new target), against 11 of 15 with 6.25 mm (the PLC rejected 12 of the
14 bottles that finished). That is an estimate on the run used for the
calibration, not a new run.

Check run with 11.1 mm (same day, same bench, same scenario and seed,
`results/j2/openplc_check_11mm_*`): 16 bottles, 13 good and 3 rejected,
against 2 good and 12 rejected before. None of the 16 had foam, so the 3
rejects are good bottles sorted out. The overfill was 12.5 mm on average this
time (standard deviation 2.0 mm, 9.0 to 15.6 mm), 1.4 mm more than an hour
earlier: the link delay itself moves from one session to the next. The 3
rejected bottles are the ones above 15.1 mm (15.3, 15.5 and 16.0 mm at the
check station). The simulator's watchdog also fired once, at 89.5 s:
`PLC_ALIVE` stood still for more than 0.5 s, the outputs fell to 0 for one
trace sample (the conveyor stopped while a bottle was travelling, no fill was
cut) and the line went on. Both observations support amendment A8: on this
Wi-Fi link the sort decision cannot meet F3, and the stalls are a case for the
J3 watchdogs.

## Alarms and watchdogs (J3, F4, F6, F7)

Fixed before measuring, from the step durations of a 600 s reference run (83
bottles): each delay is about 2 to 3 times the longest normal step. The
alarms are bits of the `ALARMS` register (`%QW2`, added at the end of the
I/O map, append only like it), the same in the Python reference
(`sequence.Alarm`, `AlarmParams`) and in `FB_ProductionLine`.

| Bit | Alarm | Raised when | Longest normal | Delay |
|---|---|---|---|---|
| 0 | ESTOP | emergency stop pressed | - | same scan |
| 1 | MOTOR_TRIP | thermal relay open | - | same scan |
| 2 | COMM_LOSS | `SIM_ALIVE` standing still | - | 100 ms (A9) |
| 3 | TRANSFER_IN | S2 not seen | 1.18 s | 3.0 s |
| 4 | CLAMP_JAM | clamp end switch not reached, out or back | 0.46 / 0.55 s | 1.5 s |
| 5 | FILL_TIMEOUT | set point not reached | 1.72 s | 4.0 s |
| 6 | TRANSFER_OUT | S3 not seen | 1.02 s | 3.0 s |
| 7 | TO_GATE | S4 not seen | 0.77 s | 2.0 s |
| 8 | EJECT_JAM | reject cylinder end switch not reached | 0.76 / 0.91 s | 2.0 s |
| 9 | TO_EXIT | S5 not seen | 0.77 s | 2.0 s |
| 10 | EXIT_JAM | S5 occupied | 0.5 s pulse | 1.5 s |
| 11 | VALVE_LEAK | level up by more than 1.5 mm during SETTLE (mean of scans 26-30 against 46-50), valve closed | noise about 0.3 mm | end of SETTLE |
| 12 | SENSOR_STUCK | both end switches of a cylinder at once, or S2, S3 or S4 on in a step where the only bottle cannot be there | - | same scan / 100 ms |

An alarm latches and puts the line in FAULT: every output at 0 except the
fault lamp. Acknowledge clears the alarms whose cause is gone and keeps the
others; with none left the line is STOPPED and waits for a new start edge. A
stuck-at-0 sensor shows as the watchdog of the step that waits for it, or
earlier as SENSOR_STUCK when the bottle it missed reaches the next sensor.

**Link (F7, amendment A9).** The PLC watches `SIM_ALIVE`; the simulator, like
a remote I/O, watches `PLC_ALIVE` and drops the outputs when it stands still.
In the reference driver a lost link now freezes the PLC's inputs, as
OpenPLC's master keeps the last values, and the simulator keeps the last
outputs until its watchdog drops them. Software in the loop, both watchdogs
are 100 ms; the value for the bench is fixed at J5 on the cable.

Checks:

- `tests/test_faults_j3.py`, closed loop (simulator + reference), one scenario
  per fault, the delay measured from the moment the fault can first be seen
  and compared with the delays above written by hand in the test, + 200 ms
  (F4): thermal trip, clamp jam, eject jam, exit jam, 10 % valve leak, S2
  stuck at 0, S3 stuck at 1, S4 and S5 stuck at 0, clamp switches both on;
  the emergency stop at three points of the cycle, every actuator at 0 on the
  next step (F6); a lost link, outputs dropped and COMM_LOSS raised within
  100 ms + 3 polling periods (F7). A delay doubled in the code (clamp 3 s)
  makes the test fail.
- `plc/production/tests/test_production_line.st`, by hand: TRANSFER_IN after
  its delay (bit 3 = 8), COMM_LOSS at the 10th still scan (bit 2 = 4) and its
  clearing, both clamp switches (4096), a 2 mm leak (2048) and a 1 mm rise
  that is not one, ESTOP kept while the button is pressed.
- `scenarios/replay_j3_faults.toml` recorded on the reference (11500 scans:
  clamp jam, leak, exit jam, S3 stuck at 1, thermal trip, emergency stop, lost
  link, stop button, each acknowledged and restarted) and replayed on
  `ProductionMain` with STruC++: every output and the `ALARMS` word equal on
  every scan. Three broken versions fail it: an acknowledgement that clears
  nothing, an S3 check that forgets the steps after the gate, a leak
  threshold ten times too wide.

### Alarms on OpenPLC (J3, 2026-12-12, Wi-Fi bench)

`ProductionMain` with its alarms uploaded to the Pi, two runs with the
simulator (`results/j3/`, scenarios `openplc_j3_faults*.toml`):

- After an upload, OpenPLC's Modbus master took about 15 s to reach the
  simulator. Until then it reads every input at 0, so the program latched
  ESTOP, MOTOR_TRIP and COMM_LOSS, as intended; the second scenario starts its
  faults after 20 s for that reason.
- Raised as expected: ESTOP (cleared by the acknowledgement once released),
  CLAMP_JAM 1.5 s after the clamp was commanded (22.3 s to 23.8 s, traces
  sampled every 100 ms), VALVE_LEAK at the end of the first settle after the
  leak started (35 s to 38.1 s), COMM_LOSS during the 1 s link cut, with the
  simulator dropping the outputs 0.5 s after the cut (its bench default).
- After the link cut and the restart, SENSOR_STUCK at 59.3 s: the bottle was
  between the two stations while the program waited for it elsewhere. During
  the cut OpenPLC's master kept the last inputs it had read
  (keep-last-value), so the program ran on stale inputs until COMM_LOSS. The
  alarm caught the mismatch. Reading every input as 0 on a lost link
  (`set-to-zero`) would stop the line on the first failed poll, through the
  normally closed contacts; it is left as it is until the bench value of the
  link watchdog is measured at J5.
- COMM_LOSS also rose with no injected fault: once in the first run (60.4 s,
  simulator never more than 20 ms late, so the link) and twice in the second,
  where the simulator itself fell 120 ms behind once (164 late steps, one
  resync), so the PC may share the blame there. This is what amendment A9
  expected: 100 ms is too short for this Wi-Fi bench.

## ISA-18.2 alarm states, acknowledgement and set point from the SCADA (J4)

Each alarm has an active bit (its cause is present now; an event alarm, a
step that timed out or a leak found at the end of SETTLE, has no lasting
cause and stays active until acknowledged) and an unacknowledged bit (set by
each new occurrence, cleared by an acknowledgement from the button or the
SCADA). That gives the four ISA-18.2 states: active unacknowledged, active
acknowledged, cleared unacknowledged, normal. `ALARMS` (`%QW2`) is active OR
unacknowledged, so an alarm acknowledged while active returns to normal by
itself when its cause goes; at J3 it waited for a second acknowledgement.
Bits 0-12 stop the line (FAULT) as before. Two warnings that do not stop it
were added: TANK_HIGH (bit 13, tank above 0.80 m) and TANK_LOW (bit 14, below
0.20 m), around the 0.50 m set point.

For the SCADA, `ProductionMain` adds program variables reached over OPC UA:
`scada_ack` (acknowledges like the button for one scan, then the program
clears it), `tank_setpoint_m` (the tank set point, kept within 0.10-0.90 m),
`alarms_active` and `alarms_unacked`. None of them is on the Modbus map.

Checks: `tests/test_alarms_isa.py` (closed loop: the four states, a new
occurrence after an acknowledgement, an event alarm, a set point of 0.85 m
from the SCADA raising TANK_HIGH while the line keeps running); three new
hand tests in `test_production_line.st`; the generated vectors now compare
`alarms_active` and `alarms_unacked` with the reference on every scan, and
the F16 and J3 recordings still replay equal on `ProductionMain`.

## OPC UA server and the read-only account (J4, F14)

`softplc_lab.opcua_server` writes the OPC UA server of the production
program in the OpenPLC Editor 4.4.1 format: 51 nodes (every located input
and output, `alarms`, `alarms_active`, `alarms_unacked`, `scada_ack`,
`tank_setpoint_m`, the line's mode, step, counters and pump command, the
per-bottle features), one security profile (Basic256Sha256, sign and
encrypt, user name; no anonymous access), and two accounts:

| Account | Reads | Writes |
|---|---|---|
| `viewer` | every node | none (F14) |
| `operator` (the SCADA) | every node | `scada_ack`, `tank_setpoint_m` |

The editor keeps OPC UA passwords in clear in the project file, so the
repository holds no account: `tools/upload_plc.ps1 -WithOpcUa` asks for the
two passwords, writes a temporary copy of the project with them, uploads it
and deletes it. The runtime receives only their hashes (checked in the built
`conf/opcua.json`). `tests/test_opcua_server.py` checks that no password is
committed, that the viewer can write nothing and the operator only the two
SCADA variables.

The bind address is the Pi's own address, taken from `-PiHost`. With
`0.0.0.0` the OpenPLC v4.4.1 plugin chooses an address itself, and on this
Pi it fell back to the host name, which resolves to `127.0.1.1`: the server
listened, but only the Pi could reach it.

F14 on the Pi (2026-12-13, Wi-Fi bench, `results/j4/opcua_f14.json`):
`softplc-opcua-check` logs in as each account with a self-signed client
certificate, reads every node and writes each one back with the value just
read. `viewer`: 51 nodes read, 51 writes refused. `operator`: 51 read,
writes accepted on `scada_ack` and `tank_setpoint_m` only, 49 refused. The
plugin answers a refused write with `BadInternalError` rather than
`BadUserAccessDenied`; the check counts any Bad status as a refusal.

## SCADA with FUXA (J4)

FUXA 1.3.6 (MIT) runs on the PC, installed with npm outside the repository;
its OPC UA driver is node-opcua 2.149.0, installed through FUXA's plugin
manager. The whole FUXA project is generated by code (`softplc-fuxa-project`,
`src/softplc_lab/fuxa_project.py` and `fuxa_views.py`) and loaded through
FUXA's API, so it is reviewed and tested like the rest
(`fuxa/project.json` is the file for the Pi):

- one OPC UA device, signed and encrypted, logged in as `operator`; the
  password goes to FUXA's own storage (`--load`), never into the file;
- one tag per node of the PLC's OPC UA server (51), history (DAQ) on the
  tank level and set point, pump command, alarm words, mode and counters;
- one FUXA alarm per bit of `ALARMS`, line-stopping alarms as high-high and
  the tank warnings as high, ack mode "float": the PLC holds the ISA-18.2
  states and the operator acknowledges it with the Acknowledge button;
- the synoptic: sensors, end switches and actuators as lamps, counters, mode
  and step, tank bar, set point field and pump command, a tank trend, and
  for each alarm two lamps bound directly to its bit in `alarms_active` and
  `alarms_unacked`.

FUXA's alarm engine checks once a second and raises an alarm on the second
check that sees it, so its alarm list lags the PLC by 1 to 2 s. F5 (at most
1 s) is therefore measured on the synoptic's lamps, which follow the OPC UA
subscription; the alarm list and its history serve F8.

To build the SCADA without the Pi, `softplc-opcua-gateway` stands in for the
PLC's OPC UA server on the PC: same namespace, node ids, types, accounts and
security, fed by the live simulator and the reference sequence (which the ST
program equals scan by scan). Its rights were checked with the F14 tool (same
result as the Pi). Two bugs of the stand-in were found and fixed on the way:
asyncua's Admin role ignores node write access (both accounts are now
Users), and the set point node started at 0 instead of the PLC's 0.5 m.

Checked against the stand-in (2026-12-13): FUXA reads the 51 tags; a set
point of 0.85 m typed in the synoptic reached the PLC, the pump went to full
speed and TANK_HIGH lit active and unacknowledged at 0.8046 m while the line
kept running; the Acknowledge button cleared the unacknowledged bit and left
the alarm active, acknowledged. Two FUXA details were found on the way: the
device security must be posted as an object (a JSON string is stored twice
encoded and FUXA connects without security), and the layout needs
`inputdialog`, which FUXA reads without checking it exists.

### F5 and F8 on the Pi (2026-12-14, Wi-Fi bench)

`softplc-scada-check` runs `scenarios/scada_f5_f8.toml` on the simulator
driven by OpenPLC, with FUXA connected to the PLC over OPC UA, and takes
every time on the PC's clock: T1 when the simulator reads the bit rise in
the `ALARMS` register the PLC writes, T0 when the emergency stop or thermal
input changes, T2 when FUXA stores the new `alarms_active` in its history.
Report: `results/j4/scada_f5_f8.json`.

- F5: from the PLC bit to FUXA, 0.04 to 0.13 s (two emergency stops, thermal
  trip, exit jam, and two fill timeouts); from the input, 0.18 to 0.19 s.
  Within the 1 s limit. COMM_LOSS is not measured: it rises when the Modbus
  link is cut, so its T1, read through that link, is not when the PLC
  raised it.
- F8: in FUXA's history, the emergency stop (twice, once acknowledged while
  still pressed), the thermal trip and the exit jam follow exactly the
  ISA-18.2 state sequences of the reference on the same scenario. The bench
  added alarms the scenario does not contain: COMM_LOSS about twenty times in
  90 s (the hotspot's Wi-Fi stalls longer than the 100 ms of amendment A9) and
  FILL_TIMEOUT twice (inputs frozen during a stall); they are listed in the
  report, not compared.

Three things had to be fixed before this run. FUXA was refreshing its OPC UA
values once a second (the device's `polling`, which FUXA uses as sampling and
publishing interval); it is now 100 ms, the PLC server's own cycle. The first
version of the tool polled FUXA's API every 20 ms and hit its limit of 1000
requests per 5 minutes; T2 now comes from FUXA's history and nothing polls
during the run. That version also kept one input time for both emergency
stops; the 55 s it gave for the second one was removed from the report and
the verdicts recomputed (`--reevaluate`).

### Demo recording attempt on Wi-Fi (2026-12-14)

`scenarios/demo_j4.toml` (production, then a clamp jam and its alarm,
acknowledged and restarted) was run on the bench to record the trace of the
online demo (F12). On the reference it gives CLAMP_JAM at 64.9 s and 11 good
bottles. On the bench (`results/j4/demo_attempt_wifi*`) the line stopped at
37.6 s on a COMM_LOSS no fault caused: a Wi-Fi stall longer than the 100 ms
watchdog. It stayed in fault until the acknowledgement at 70 s, so the clamp
jam came while the line was stopped and never showed. It stopped again at
73.9 s for the same reason, and made 2 bottles instead of 11. That run shows
the link, not the line. A clean recording needs the Ethernet link of J5.

## Amendment 1 (2026-11-16): buffer tank with a PI level loop

### Why

Every actuator of the bottling line is on/off. Two projects that reuse this
plant need a continuous loop as well:

- plc-drift-twin can watch a slow degradation of a regulated part;
- a stealthy-attack bench needs a measured value that the PLC acts on at
  every scan, so that a forged reading has a physical effect, and a
  continuous command in which a small secret signal can be hidden
  (physical watermarking against replay attacks).

The tank is the smallest addition that gives both without touching the
existing sequence.

### What is added

| Part | Model |
|---|---|
| Buffer tank | 0.30 m diameter, 1.0 m high, upstream of the filling valve. Mass balance `A dh/dt = q_pump - q_draw`. Overflow above 1.0 m is spilled and counted. |
| Pump | Variable speed, 0.4 L/s at full speed, first-order speed response (tau = 0.5 s). |
| Draw | The liquid that goes into the bottle, computed from the bottle level rise (65 mm bottle). A pressure regulator sits between tank and nozzle, so the tank level does not change the filling rate, except when the tank is empty: then the bottle fills only with what the tank can give. |
| Level sensor | First-order lag (tau = 0.1 s), 1 mm noise per scan. |
| PLC program | A PI block (future `FB_TankPI`) reads the level and writes the pump speed every 10 ms scan. Set point 0.50 m, Kp = 35 /m, Ti = 20 s, conditional-integration anti-windup, output clamped to [0, 1]. |

The sizing and the PI tuning are worked out by hand in the docstring of
`TankParams` (`plant/params.py`): average draw about 0.13 L/s, pump at about
a third of its speed, crossover 0.2 rad/s, phase margin about 70 degrees.

### What does not change

The bottling sequence, its timing, its features (`f1` to `f6`), its drifts
and nuisances, the 10 ms scan, the jitter measurement and its pass
criterion, and the milestone plan.

The tank is off by default (`LineParams.tank = None`). With it off, the
simulator produces exactly the same numbers as before the amendment (checked
with a SHA-256 of all output columns before and after the change). With it
on, the bottling columns stay identical as long as the tank never runs dry,
and seven tank columns are added (`TANK_COLUMNS` in `plant/line.py`). So the
datasets of plc-drift-twin keep their schema and their values.

### Signals for the Modbus map

The full register map is written with the process program. The tank adds:

| Signal | Direction | Unit on the wire |
|---|---|---|
| Tank level | simulator -> PLC | UINT, 0.1 mm per count (0 to 10 000 = 0 to 1.000 m) |
| Pump speed command | PLC -> simulator | UINT, 0.01 % per count (0 to 10 000 = 0 to 100.00 %) |
| Level set point | inside the PLC (%MW), writable from the SCADA | same as the level |

### Still to do (at the milestone that writes the process program)

- ~~`FB_TankPI` in Structured Text, with STruC++ unit tests compared against
  `plant.tank.pi_scan` on the same inputs~~ done at J2 (F9), see below;
- the two registers in the simulator's Modbus map;
- a level trend and a high/low level alarm in the SCADA.
