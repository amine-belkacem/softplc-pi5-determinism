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

- `FB_TankPI` in Structured Text, with STruC++ unit tests compared against
  `plant.tank.pi_scan` on the same inputs;
- the two registers in the simulator's Modbus map;
- a level trend and a high/low level alarm in the SCADA.
