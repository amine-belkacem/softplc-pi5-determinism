# softplc-pi5-determinism

**Work in progress (J0: bench bring-up).**

A virtual bottling line (filling, level check, reject sorting, injected
faults) simulated in Python on a PC and driven over Modbus TCP by a real
soft-PLC, OpenPLC Runtime v4, running on a Raspberry Pi 5. Supervision goes
through OPC UA into a SCADA with alarms and history.

The point of the project is one question I wanted a measured answer to: is a
soft-PLC on a stock Linux ARM board deterministic enough to replace a
classic PLC? I measure the scan-cycle jitter at three levels (kernel
latency with cyclictest, the instrumented PLC scan, and end-to-end
sensor-to-actuator latency), with the standard kernel and with PREEMPT_RT,
idle and under load.

No results yet. Nothing in this repository will be presented as a result
until it comes from a measurement that can be replayed with the scripts here.

## Layout

| Path | Content |
|---|---|
| `src/softplc_lab/` | Python tooling (J0: Modbus bring-up probe) |
| `src/softplc_lab/plant/` | Physics of the bottling line, vectorised over N lines (also used by [plc-drift-twin](https://github.com/amine-belkacem/plc-drift-twin)) |
| `src/softplc_lab/live.py` | The line as the PLC sees it: sensors, buttons, injectable faults |
| `src/softplc_lab/sequence.py` | Reference PLC program in Python, the model for the ST version |
| `src/softplc_lab/simulator.py` | The live line behind a real-time Modbus TCP server (`softplc-sim`) |
| `src/softplc_lab/trace.py`, `view.py`, `viewer/` | 100 ms traces (JSON Lines) and the read-only live view in a browser, which also replays a recorded trace |
| `src/softplc_lab/plant/falsify.py`, `watermark.py` | Sensor falsification hook (F15) and watermark input on the pump command (F17), both off by default |
| `scenarios/` | TOML scenarios: seed, drift, operator presses, faults, communication loss |
| `plc/` | IEC 61131-3 Structured Text programs and their ST unit tests |
| `plc/production/` | The J2 PLC program: `FB_ProductionLine` (Grafcet and modes), `FB_TankPI`, `FB_CycleFeatures`, `ProductionMain` (register map) |
| `tools/gen_st_vectors.py` | Generates the ST test vectors from the Python reference |
| `src/softplc_lab/replay.py` | Records the register map scan by scan and replays it on any ST program with STruC++ (`softplc-replay`, F16) |
| `tools/make_remote_device.py` | Writes the OpenPLC Modbus master device that polls the simulator |
| `pi/` | Scripts that run on the Raspberry Pi |
| `docs/SPEC.md` | Requirements, pass criteria fixed before measuring, amendments |
| `docs/IO_MAP.md` | Modbus addresses, units and seed ranges, generated from `src/softplc_lab/io_map.py` |
| `docs/SETUP.md` | Bench wiring and installation, step by step |
| `docs/PROCESS.md` | What the simulator models, and its amendments (buffer tank with a PI level loop) |
| `results/` | Raw measurement outputs, one folder per milestone |

## Running the tests

```bash
python -m pip install -e ".[dev]"
python -m pytest
```

The ST tests run with the STruC++ test runner, version 1.0.0 like the CI
(`strucpp ... --test ...`, see `.github/workflows/ci.yml`). On Windows it needs
a g++ (MinGW-w64), given with `--gpp`. Some ST tests are generated from the
Python reference by `python tools/gen_st_vectors.py`; the CI fails if they are
out of date.

STruC++ 1.0.0 silently ignores an `ASSERT_*` written inside `FOR` or `IF`: the
test passes even when that assertion is false. Loops in the ST tests therefore
only collect the worst gap, and the assertions come after the loop;
`tests/test_st_files.py` rejects any nested assertion.

## License

MIT for the code in this repository. OpenPLC Runtime (GPL-3.0) is not
vendored: it is cloned at a pinned commit by `pi/install_openplc_runtime.sh`.
