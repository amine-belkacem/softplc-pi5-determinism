"""Real-time simulator: the live line behind a Modbus TCP server.

The simulator plays the remote I/O of the line. The PLC (OpenPLC on the Pi,
from J2) polls it; at J1 the Python reference sequence can drive it instead,
inside the same process. Addresses come from ``io_map``.

Two threads:

* the step thread runs one 10 ms step of ``LiveLine`` per period. It paces
  itself with ``time.sleep``: on Windows an asyncio timer wakes up 8 ms late
  on average (system tick 15.6 ms), ``time.sleep`` about 0.4 ms;
* the server thread runs the pymodbus server in its own event loop.

They share the pymodbus datastore. Each table is written by one slice
assignment, so a request never sees half a table.

What a real remote I/O module would also do, and this one does:

* ``SIM_ALIVE`` counts steps, so the PLC can see the simulator stop;
* it watches ``PLC_ALIVE``: when the counter stands still longer than the
  watchdog delay, the outputs fall to 0 (safe state), whatever the coils say.

A ``comm_loss`` entry of a scenario shuts the server down for a while: the
PLC gets no answer at all, as when a cable is pulled. The plant keeps running.

Run it with ``softplc-sim --help``.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import threading
import time
import tomllib
from collections.abc import Iterable
from dataclasses import dataclass, field, fields, replace
from pathlib import Path

from pymodbus.datastore import ModbusDeviceContext, ModbusSequentialDataBlock, ModbusServerContext
from pymodbus.server import ModbusTcpServer

from . import io_map as io
from . import trace
from .live import Fault, FaultKind, Inputs, LiveLine, Outputs
from .plant.falsify import SensorHook
from .plant.watermark import PumpSignal
from .plant.drift import DriftKind, DriftShape, LineSpec
from .plant.params import LineParams, SortingParams, TankParams
from .sequence import ReferenceSequence

DEFAULT_PORT = 5020  # 502 needs root on Linux; OpenPLC's master is told the port
DEFAULT_WATCHDOG_S = 0.5
COUNTER_MOD = 65536
BUTTONS = ("start", "stop", "ack", "estop")
# A step thread this far behind stops catching up and starts again from now.
RESYNC_AFTER_STEPS = 10

# pymodbus function codes used to reach the datastore directly.
_FC = {io.Table.INPUT_BIT: 2, io.Table.INPUT_WORD: 4, io.Table.OUTPUT_BIT: 1, io.Table.OUTPUT_WORD: 3}


# --- registers <-> physical values -------------------------------------------


def _size(table: io.Table) -> int:
    return 1 + max(s.address for s in io.signals_in(table))


def input_bits(inp: Inputs) -> list[bool]:
    """Discrete inputs in address order."""
    return [bool(getattr(inp, s.name.lower())) for s in io.signals_in(io.Table.INPUT_BIT)]


def input_words(inp: Inputs, sim_alive: int) -> list[int]:
    """Input registers in address order."""
    words = []
    for s in io.signals_in(io.Table.INPUT_WORD):
        if s is io.SIM_ALIVE:
            words.append(sim_alive % COUNTER_MOD)
        else:
            words.append(s.encode(getattr(inp, s.name.lower())))
    return words


def outputs_from(coils: list[bool], holding: list[int]) -> Outputs:
    """PLC outputs read from the coils and holding registers."""
    values: dict[str, object] = {}
    for s in io.signals_in(io.Table.OUTPUT_BIT):
        values[s.name.lower()] = bool(coils[s.address])
    for s in io.signals_in(io.Table.OUTPUT_WORD):
        if isinstance(s, io.Analog):
            values[s.name.lower()] = s.decode(holding[s.address])
        elif s is not io.PLC_ALIVE:
            values[s.name.lower()] = holding[s.address]
    return Outputs(**values)


def output_registers(out: Outputs, plc_alive: int) -> tuple[list[bool], list[int]]:
    """Coils and holding registers for given outputs (reference driver only)."""
    coils = [bool(getattr(out, s.name.lower())) for s in io.signals_in(io.Table.OUTPUT_BIT)]
    words = []
    for s in io.signals_in(io.Table.OUTPUT_WORD):
        if s is io.PLC_ALIVE:
            words.append(plc_alive % COUNTER_MOD)
        elif isinstance(s, io.Analog):
            words.append(s.encode(getattr(out, s.name.lower())))
        else:
            words.append(int(getattr(out, s.name.lower())) & 0xFFFF)
    return coils, words


# --- scenario -----------------------------------------------------------------


@dataclass(frozen=True)
class Press:
    """An operator's hand on a button from ``at_s`` (included) for ``hold_s``."""

    button: str
    at_s: float
    hold_s: float = 0.2

    def __post_init__(self) -> None:
        if self.button not in BUTTONS:
            raise ValueError(f"unknown button {self.button!r}, expected one of {BUTTONS}")
        if self.at_s < 0.0 or not self.hold_s > 0.0:
            raise ValueError(f"need at_s >= 0 and hold_s > 0, got {self.at_s}, {self.hold_s}")

    def held(self, step: int, dt: float) -> bool:
        """Counted in whole steps: 0.1 + 0.2 is not 0.3 in floating point."""
        first = round(self.at_s / dt)
        return first <= step < first + round(self.hold_s / dt)


@dataclass(frozen=True)
class Window:
    """The server is down from ``start_s`` (included) to ``end_s`` (excluded)."""

    start_s: float
    end_s: float

    def __post_init__(self) -> None:
        if not 0.0 <= self.start_s < self.end_s < math.inf:
            raise ValueError(f"need 0 <= start_s < end_s < inf, got {self.start_s}, {self.end_s}")

    def covers(self, step: int, dt: float) -> bool:
        return round(self.start_s / dt) <= step < round(self.end_s / dt)


@dataclass(frozen=True)
class Scenario:
    seed: int = 1000
    duration_s: float = math.inf
    noisy: bool = True
    # Reference driver only: the sequence starts in automatic run, with no
    # start button, exactly like a batch run (F13 compares the two).
    running_at_start: bool = False
    drift: dict = field(default_factory=dict)  # LineSpec fields after the seed
    presses: tuple[Press, ...] = ()
    faults: tuple[Fault, ...] = ()
    comm_loss: tuple[Window, ...] = ()

    def __post_init__(self) -> None:
        if not any(first <= self.seed <= last for _, first, last in io.SEED_RANGES):
            raise ValueError(f"seed {self.seed} is in no range of docs/IO_MAP.md")
        if not self.duration_s > 0.0:
            raise ValueError(f"duration_s must be > 0, got {self.duration_s}")

    def spec(self) -> LineSpec:
        d = dict(self.drift)
        if "kind" in d:
            d["kind"] = DriftKind[str(d["kind"]).upper()]
        if "shape" in d:
            d["shape"] = DriftShape[str(d["shape"]).upper()]
        return LineSpec(seed=self.seed, n_cycles=1, **d)

    def params(self) -> LineParams:
        base = LineParams()
        # The operator gives the PLC its recipe: no random recipe change.
        fixed = replace(base.nuisances, recipe_change_prob=0.0)
        return LineParams(tank=TankParams(), sorting=SortingParams(), nuisances=fixed, noisy=self.noisy)

    @classmethod
    def from_toml(cls, text: str) -> Scenario:
        data = tomllib.loads(text)
        known = {"seed", "duration_s", "noisy", "running_at_start", "drift", "press", "fault"}
        unknown = set(data) - known
        if unknown:
            raise ValueError(f"unknown scenario keys {sorted(unknown)}")
        drift = dict(data.get("drift", {}))
        allowed = {f.name for f in fields(LineSpec)} - {"seed", "n_cycles"}
        if set(drift) - allowed:
            raise ValueError(f"unknown drift keys {sorted(set(drift) - allowed)}")
        faults, windows = [], []
        for entry in data.get("fault", []):
            entry = dict(entry)
            kind = str(entry.pop("kind")).lower()
            if kind == "comm_loss":
                windows.append(Window(**entry))
                continue
            if "sensor" in entry:
                entry["sensor"] = str(entry["sensor"]).upper()
            faults.append(Fault(FaultKind(kind), **entry))
        return cls(
            seed=int(data.get("seed", 1000)),
            duration_s=float(data.get("duration_s", math.inf)),
            noisy=bool(data.get("noisy", True)),
            running_at_start=bool(data.get("running_at_start", False)),
            drift=drift,
            presses=tuple(Press(**p) for p in data.get("press", [])),
            faults=tuple(faults),
            comm_loss=tuple(windows),
        )

    @classmethod
    def load(cls, path: Path) -> Scenario:
        return cls.from_toml(path.read_text(encoding="utf-8"))


# --- the simulator --------------------------------------------------------------


@dataclass
class Stats:
    steps: int = 0
    late_steps: int = 0  # started more than one period after their due time
    resyncs: int = 0
    max_late_ms: float = 0.0
    watchdog_trips: int = 0
    server_restarts: int = 0


class Simulator:
    """The line, its datastore, and one ``tick`` per 10 ms step.

    ``tick`` does not sleep and needs no network, so the tests drive it scan by
    scan. ``start`` adds the server thread and the paced step thread.
    """

    def __init__(
        self,
        scenario: Scenario | None = None,
        driver: str = "plc",
        watchdog_s: float = DEFAULT_WATCHDOG_S,
        sensor_hook: SensorHook | None = None,
        pump_signal: PumpSignal | None = None,
    ) -> None:
        if driver not in ("plc", "reference"):
            raise ValueError(f"driver must be 'plc' or 'reference', got {driver!r}")
        if pump_signal is not None and driver != "reference":
            # With OpenPLC the signal belongs in the PLC program, not in the plant.
            raise ValueError("a pump signal needs the reference driver")
        self.scenario = scenario or Scenario()
        self.driver = driver
        params = self.scenario.params()
        self.line = LiveLine(self.scenario.spec(), params, self.scenario.faults, sensor_hook)
        self.dt = params.plc.scan_s
        self.watchdog_steps = round(watchdog_s / self.dt)
        self.reference = (
            ReferenceSequence(
                params, self.line.setpoint_m, self.scenario.running_at_start, pump_signal
            )
            if driver == "reference" else None
        )

        tables = {t: _size(t) for t in io.Table}
        # ModbusDeviceContext adds 1 to every address (pymodbus 3.11), so the
        # blocks start at 1 to put wire address 0 on the first value.
        self.device = ModbusDeviceContext(
            di=ModbusSequentialDataBlock(1, [False] * tables[io.Table.INPUT_BIT]),
            ir=ModbusSequentialDataBlock(1, [0] * tables[io.Table.INPUT_WORD]),
            co=ModbusSequentialDataBlock(1, [False] * tables[io.Table.OUTPUT_BIT]),
            hr=ModbusSequentialDataBlock(1, [0] * tables[io.Table.OUTPUT_WORD]),
        )
        self._tables = tables
        self.sim_alive = 0
        self.stats = Stats()
        self.applied = Outputs()  # what the actuators really got on the last step
        self.inputs: Inputs | None = None
        self.link_up = True  # False while a comm_loss window holds the server down
        self._ref_out = self.reference.outputs() if self.reference else Outputs()
        self._ref_last = self._ref_out
        self._ref_seen: Inputs | None = None
        self._ref_down_steps = 0
        self._plc_alive_seen: int | None = None
        self._still_steps = 0
        self._tripped = False
        self._on_link_change = None  # set by start(): restarts or stops the server
        # 100 ms trace (trace.py). Kept in memory for the live view, and written
        # line by line when a file is given.
        self.scenario_name = ""
        self.samples: list[dict] = []
        self._trace_file = None

    # -- datastore access --------------------------------------------------------

    def read(self, table: io.Table) -> list:
        return list(self.device.getValues(_FC[table], 0, self._tables[table]))

    def _write(self, table: io.Table, values: Iterable) -> None:
        self.device.setValues(_FC[table], 0, list(values))

    # -- one step -----------------------------------------------------------------

    @property
    def time_s(self) -> float:
        return self.line.time_s

    def tick(self) -> Inputs:
        k, dt = self.line.scans, self.dt
        op = self.line.operator
        for name in BUTTONS:
            setattr(op, name, any(p.held(k, dt) for p in self.scenario.presses if p.button == name))
        up = not any(w.covers(k, dt) for w in self.scenario.comm_loss)
        if up != self.link_up:
            self.link_up = up
            if self._on_link_change is not None:
                self._on_link_change(up)

        out = self._outputs()
        self.applied = out
        inp = self.line.step(out)
        self.sim_alive = (self.sim_alive + 1) % COUNTER_MOD
        inp = replace(inp, sim_alive=self.sim_alive)
        self.inputs = inp
        self._write(io.Table.INPUT_BIT, input_bits(inp))
        self._write(io.Table.INPUT_WORD, input_words(inp, self.sim_alive))
        if self.reference is not None:
            # While the link is down the in-process PLC keeps the last values it
            # read, like OpenPLC's master (keep-last-value), SIM_ALIVE included.
            if self.link_up or self._ref_seen is None:
                self._ref_seen = inp
            self._ref_out = self.reference.scan(self._ref_seen)
        self.stats.steps += 1
        if self.line.scans % trace.SAMPLE_STEPS == 0:
            sample = trace.sample(self)
            self.samples.append(sample)
            if self._trace_file is not None:
                self._trace_file.write(trace.dumps(sample) + "\n")
        return inp

    def record_to(self, path: Path) -> None:
        """Write the trace to ``path`` from now on (header first)."""
        path.parent.mkdir(parents=True, exist_ok=True)
        self._trace_file = path.open("w", encoding="utf-8", newline="\n")
        self._trace_file.write(trace.dumps(trace.header(self, self.scenario_name)) + "\n")

    def _outputs(self) -> Outputs:
        if self.reference is not None:
            # The in-process PLC also fills the output tables, so anyone polling
            # the server sees the same picture as with OpenPLC.
            coils, words = output_registers(self._ref_out, self.stats.steps + 1)
            self._write(io.Table.OUTPUT_BIT, coils)
            self._write(io.Table.OUTPUT_WORD, words)
            if self.link_up:
                self._ref_down_steps = 0
                self._tripped = False
                self._ref_last = self._ref_out
                return self._ref_out
            # Link down: the remote I/O keeps the last outputs it received until
            # its own watchdog drops them (F7), exactly as with OpenPLC.
            self._ref_down_steps += 1
            if self._ref_down_steps > self.watchdog_steps:
                if not self._tripped:
                    self._tripped = True
                    self.stats.watchdog_trips += 1
                return Outputs()
            return self._ref_last

        holding = self.read(io.Table.OUTPUT_WORD)
        alive = holding[io.PLC_ALIVE.address]
        if alive == self._plc_alive_seen:
            self._still_steps += 1
        else:
            self._plc_alive_seen = alive
            self._still_steps = 0
            self._tripped = False
        if self._still_steps > self.watchdog_steps:
            if not self._tripped:
                self._tripped = True
                self.stats.watchdog_trips += 1
            return Outputs()
        return outputs_from(self.read(io.Table.OUTPUT_BIT), holding)

    @property
    def watchdog_tripped(self) -> bool:
        if self.reference is not None:
            return self._ref_down_steps > self.watchdog_steps
        return self._still_steps > self.watchdog_steps

    # -- real time -----------------------------------------------------------------

    def start(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT) -> Simulator:
        self._host, self._port = host, port
        self._stop = threading.Event()
        self._loop = asyncio.new_event_loop()
        self._server: ModbusTcpServer | None = None
        ready = threading.Event()

        def serve() -> None:
            asyncio.set_event_loop(self._loop)
            self._loop.run_until_complete(self._serve(ready))

        self._server_thread = threading.Thread(target=serve, name="modbus", daemon=True)
        self._server_thread.start()
        if not ready.wait(5.0):
            raise RuntimeError("the Modbus server did not start")
        self._on_link_change = self._link_changed
        self._step_thread = threading.Thread(target=self._run, name="step", daemon=True)
        self._step_thread.start()
        return self

    async def _serve(self, ready: threading.Event) -> None:
        # pymodbus 3.11 takes the running loop in the constructor.
        self._context = ModbusServerContext(devices=self.device, single=True)
        await self._listen()
        ready.set()
        while not self._stop.is_set():
            await asyncio.sleep(0.05)
        if self._server is not None:
            await self._server.shutdown()

    async def _listen(self) -> None:
        self._server = ModbusTcpServer(self._context, address=(self._host, self._port))
        await self._server.serve_forever(background=True)  # raises if the port is taken

    async def _set_link(self, up: bool) -> None:
        if up and self._server is None:
            await self._listen()
            self.stats.server_restarts += 1
        elif not up and self._server is not None:
            server, self._server = self._server, None
            await server.shutdown()

    def _link_changed(self, up: bool) -> None:
        # Fire and forget: the step thread must not wait for the network.
        asyncio.run_coroutine_threadsafe(self._set_link(up), self._loop)

    def _run(self) -> None:
        due = time.perf_counter()
        while not self._stop.is_set() and self.time_s < self.scenario.duration_s - 1e-9:
            now = time.perf_counter()
            if now < due:
                time.sleep(due - now)
                now = time.perf_counter()
            late = now - due
            self.stats.max_late_ms = max(self.stats.max_late_ms, late * 1e3)
            if late > self.dt:
                self.stats.late_steps += 1
            if late > RESYNC_AFTER_STEPS * self.dt:
                self.stats.resyncs += 1
                due = now
            self.tick()
            due += self.dt
        self._stop.set()

    def wait(self, timeout_s: float | None = None) -> bool:
        """Block until the scenario ends (or forever). True if it ended."""
        self._step_thread.join(timeout_s)
        return not self._step_thread.is_alive()

    def stop(self) -> None:
        self._stop.set()
        self._step_thread.join(5.0)
        self._server_thread.join(5.0)
        self.close_trace()

    def close_trace(self) -> None:
        if self._trace_file is not None:
            self._trace_file.close()
            self._trace_file = None

    def __enter__(self) -> Simulator:
        return self

    def __exit__(self, *exc) -> None:
        if hasattr(self, "_stop"):
            self.stop()

    def summary(self) -> dict:
        return {
            "driver": self.driver,
            "seed": self.scenario.seed,
            "simulated_s": round(self.time_s, 6),
            "good": self.line.good,
            "rejected": self.line.rejected,
            "trace_samples": len(self.samples),
            "trace_sha256": trace.fingerprint(self.samples),
            "stats": vars(self.stats),
        }


# --- command line ------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Bottling line simulator behind a Modbus TCP server.")
    parser.add_argument("--scenario", type=Path, help="TOML scenario (see scenarios/)")
    parser.add_argument("--host", default="127.0.0.1", help="address to listen on (0.0.0.0 for the Pi)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument(
        "--driver",
        choices=("plc", "reference"),
        default="plc",
        help="who drives the line: the PLC over Modbus, or the Python reference sequence",
    )
    parser.add_argument("--watchdog", type=float, default=DEFAULT_WATCHDOG_S, metavar="S",
                        help="outputs fall to 0 when PLC_ALIVE stands still this long")
    parser.add_argument("--duration", type=float, metavar="S", help="overrides the scenario")
    parser.add_argument("--summary", type=Path, metavar="FILE", help="write a JSON summary at the end")
    parser.add_argument("--trace", type=Path, metavar="FILE", help="write the 100 ms trace (JSON Lines)")
    parser.add_argument("--view", type=int, metavar="PORT", nargs="?", const=8080,
                        help="serve the live view on http://127.0.0.1:PORT (read only)")
    args = parser.parse_args(argv)

    scenario = Scenario.load(args.scenario) if args.scenario else Scenario()
    if args.duration is not None:
        scenario = replace(scenario, duration_s=args.duration)
    sim = Simulator(scenario, args.driver, args.watchdog)
    sim.scenario_name = args.scenario.name if args.scenario else ""
    if args.trace:
        sim.record_to(args.trace)
    print(f"simulator: {args.driver} driver, seed {scenario.seed}, Modbus TCP on {args.host}:{args.port}")
    view = None
    if args.view is not None:
        from .view import LiveView

        view = LiveView(sim, port=args.view).start()
        print(f"live view: {view.url}")
    sim.start(args.host, args.port)
    try:
        while not sim.wait(1.0):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()
        if view is not None:
            view.stop()
    summary = sim.summary()
    print(json.dumps(summary, indent=2))
    if args.summary:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
