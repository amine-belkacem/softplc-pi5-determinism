"""One bottling line seen from its terminal block: actuators in, sensors out.

``LiveLine`` runs the physics of ``plant`` one 10 ms scan at a time, with the
signals of ``io_map``. It does not know who drives it: the Python reference
sequence (``sequence.py``) or the real PLC over Modbus.

On top of the physics it adds what a batch run does not need: presence
sensors, bottles that leave and arrive, the operator's buttons, and discrete
faults.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass, fields, replace
from enum import Enum

import numpy as np

from . import io_map as io
from .plant import falsify
from .plant.drift import LineSpec
from .plant.line import Commands, _BatchLine
from .plant.params import LineParams, SortingParams, TankParams

# A presence sensor sees the bottle from its trigger point up to this far past
# it. The belt coasts 0.4 m/s x 0.15 s = 60 mm after a stop, and a polled PLC
# reacts a few scans late.
SENSOR_WINDOW_M = 0.15
ENTRY_WINDOW_M = 0.05
BOTTLE_HEIGHT_M = 0.26  # liquid above this is spilled
EXIT_PULSE_S = 0.5  # a bottle leaving the line covers S5 this long
BIN_PULSE_S = 0.3  # a falling bottle covers S6 this long
JAM_N = 1.0e6  # dry friction no pressure can overcome


@dataclass(frozen=True)
class Outputs:
    """PLC outputs. The defaults are the safe state."""

    conveyor_run: bool = False
    fill_valve: bool = False
    clamp_extend: bool = False
    eject_extend: bool = False
    pump_speed: float = 0.0
    lamp_run: bool = False
    lamp_fault: bool = False
    alarms: int = 0  # ALARMS register, one bit per alarm (J3)


@dataclass(frozen=True)
class Inputs:
    """PLC inputs, in physical units. Field names are the io_map names in lower case."""

    s1_entry: bool
    s2_fill: bool
    s3_check: bool
    s4_gate: bool
    s5_good: bool
    s6_reject: bool
    clamp_extended: bool
    clamp_retracted: bool
    eject_extended: bool
    eject_retracted: bool
    motor_ok: bool
    estop_ok: bool
    pb_start: bool
    pb_stop_ok: bool
    pb_ack: bool
    level_fill: float
    level_check: float
    level_tank: float
    sim_alive: int = 0  # SIM_ALIVE as the PLC reads it; set by the simulator


@dataclass
class Operator:
    """What the operator's hands are doing. Change it between two steps."""

    start: bool = False
    stop: bool = False
    ack: bool = False
    estop: bool = False


class FaultKind(Enum):
    SENSOR_STUCK = "sensor_stuck"
    CLAMP_JAM = "clamp_jam"
    EJECT_JAM = "eject_jam"
    VALVE_LEAK = "valve_leak"
    MOTOR_TRIP = "motor_trip"
    EXIT_JAM = "exit_jam"


BIT_INPUTS = frozenset(s.name.lower() for s in io.signals_in(io.Table.INPUT_BIT))


@dataclass(frozen=True)
class Fault:
    """A fault present from ``start_s`` (included) to ``end_s`` (excluded)."""

    kind: FaultKind
    start_s: float
    end_s: float = math.inf
    sensor: str | None = None  # SENSOR_STUCK: which input, io_map name
    value: bool | None = None  # SENSOR_STUCK: stuck at this
    leak: float = 0.1  # VALVE_LEAK: share of the full flow

    def __post_init__(self) -> None:
        if not 0.0 <= self.start_s < self.end_s:
            raise ValueError(f"need 0 <= start_s < end_s, got {self.start_s}, {self.end_s}")
        if self.kind is FaultKind.SENSOR_STUCK:
            if self.sensor is None or self.sensor.lower() not in BIT_INPUTS:
                raise ValueError(f"unknown on/off sensor {self.sensor!r}")
            if self.value is None:
                raise ValueError("a stuck sensor needs the value it is stuck at")
        elif self.sensor is not None or self.value is not None:
            raise ValueError(f"sensor and value only apply to {FaultKind.SENSOR_STUCK.name}")
        if not 0.0 < self.leak <= 1.0:
            raise ValueError(f"leak must be in (0, 1], got {self.leak}")


class _Plant(_BatchLine):
    """The batch physics, where an open valve may find no bottle under it.

    It also counts the liquid spilled outside a bottle, for the traces. That
    only reads the physics, never changes it.
    """

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        # Liquid that missed the bottle, in metres of bottle level. The plant does
        # not draw it from the tank (it never did in the batch), so it is the
        # liquid lost, not a tank balance.
        self.spilled_m = 0.0

    def _into_bottle(self, rise: np.ndarray) -> np.ndarray:
        d = self.p.conveyor.distance_in_m
        under = (self.pos >= d) & (self.pos < d + SENSOR_WINDOW_M)
        into = np.where(under, np.minimum(rise, np.maximum(BOTTLE_HEIGHT_M - self.level, 0.0)), 0.0)
        self.spilled_m += float(rise[0] - into[0])
        return into



class LiveLine:
    """One line, one scan per ``step``. Drifts of ``spec`` apply as in a batch run."""

    def __init__(
        self,
        spec: LineSpec,
        params: LineParams | None = None,
        faults: Iterable[Fault] = (),
        sensor_hook: falsify.SensorHook | None = None,
    ) -> None:
        params = params or LineParams()
        # The PLC program always drives the whole line, tank and gate included.
        self.params = replace(
            params,
            tank=params.tank or TankParams(),
            sorting=params.sorting or SortingParams(),
        )
        # The batch engine stores one record per cycle; nothing is stored here.
        self._plant = _Plant([replace(spec, n_cycles=1)], self.params)
        self.faults = tuple(faults)
        # F15: what the PLC receives instead of the three measured values.
        self.sensor_hook = sensor_hook
        self.true_readings: tuple[float, float, float] | None = None
        self.operator = Operator()
        self.scans = 0
        self.good = 0
        self.rejected = 0
        self._gone = False  # the bottle left the line, the next one can come
        self._exit_left = 0  # scans S5 and S6 still see the leaving bottle
        self._bin_left = 0

        cv, so = self.params.conveyor, self.params.sorting
        self._dt = self.params.plc.scan_s
        self._check_m = cv.distance_in_m + cv.distance_out_m
        self._gate_m = self._check_m + so.distance_gate_m
        self._exit_m = self._gate_m + so.distance_exit_m

    @property
    def time_s(self) -> float:
        return self.scans * self._dt

    @property
    def setpoint_m(self) -> float:
        return self.params.fill.recipes_m[int(self._plant.recipe[0])]

    @property
    def bottle_level_m(self) -> float:
        """True level in the bottle on the line. Ground truth, the PLC never sees it."""
        return float(self._plant.level[0])

    @property
    def bottle_position_m(self) -> float:
        return float(self._plant.pos[0])

    @property
    def tank_level_m(self) -> float:
        return float(self._plant.tk_level[0])

    def active_faults(self) -> list[Fault]:
        """Faults in force during the coming step. Counted in whole steps:
        0.1 + 0.2 is not 0.3 in floating point."""
        k = self.scans

        def step(t: float) -> float:
            return t if math.isinf(t) else round(t / self._dt)

        return [f for f in self.faults if step(f.start_s) <= k < step(f.end_s)]

    def _active(self, kind: FaultKind) -> list[Fault]:
        return [f for f in self.active_faults() if f.kind is kind]

    def step(self, out: Outputs) -> Inputs:
        """Apply the PLC outputs for one scan and return what its sensors read."""
        pl = self._plant
        if self._gone and pl.so_x[0] <= self.params.sorting.cylinder.switch_retracted_m:
            pl.cycle += 1
            pl._start_cycle(np.ones(1, dtype=bool))
            self._gone = False

        leaks = self._active(FaultKind.VALVE_LEAK)
        pl.valve_leak[0] = max((f.leak for f in leaks), default=0.0)
        pl.clamp_jam_n[0] = JAM_N if self._active(FaultKind.CLAMP_JAM) else 0.0
        pl.eject_jam_n[0] = JAM_N if self._active(FaultKind.EJECT_JAM) else 0.0
        tripped = bool(self._active(FaultKind.MOTOR_TRIP))
        blocked = bool(self._active(FaultKind.EXIT_JAM))

        one = np.ones(1, dtype=bool)
        was_in_bin = bool(pl.so_in_bin[0])
        pl.physics(
            Commands(
                conveyor=one & (out.conveyor_run and not tripped),
                valve=one & out.fill_valve,
                clamp=one & out.clamp_extend,
                eject=one & out.eject_extend,
                pump=np.array([min(max(out.pump_speed, 0.0), 1.0)]),
            ),
            one,
        )
        self._move_bottles_out(was_in_bin, blocked)
        inputs = self._read(tripped, blocked, out)
        pl.step_in_cycle += 1
        self.scans += 1
        return inputs

    def _move_bottles_out(self, was_in_bin: bool, blocked: bool) -> None:
        pl = self._plant
        pos = float(pl.pos[0])
        self._exit_left = max(self._exit_left - 1, 0)
        self._bin_left = max(self._bin_left - 1, 0)
        if self._gone:
            pl.so_in_bin[0] = was_in_bin
            return
        at_gate = self._gate_m <= pos < self._gate_m + SENSOR_WINDOW_M
        if pl.so_in_bin[0] and not was_in_bin:
            if at_gate:
                self._gone = True
                self.rejected += 1
                self._bin_left = round(BIN_PULSE_S / self._dt)
            else:
                pl.so_in_bin[0] = False  # the rod pushed air
        elif pos >= self._exit_m and not blocked:
            self._gone = True
            self.good += 1
            self._exit_left = round(EXIT_PULSE_S / self._dt)

    def _read(self, tripped: bool, blocked: bool, out: Outputs) -> Inputs:
        pl = self._plant
        here = not self._gone
        pos = float(pl.pos[0])

        def sees(start: float, width: float = SENSOR_WINDOW_M) -> bool:
            return here and start <= pos < start + width

        y1, y1_clean, y2 = pl.level_readings()
        cy, ej = self.params.cylinder, self.params.sorting.cylinder
        s2, s3 = sees(self.params.conveyor.distance_in_m), sees(self._check_m)
        op = self.operator
        inputs = Inputs(
            s1_entry=sees(0.0, ENTRY_WINDOW_M),
            s2_fill=s2,
            s3_check=s3,
            s4_gate=sees(self._gate_m),
            s5_good=self._exit_left > 0 or blocked or (here and pos >= self._exit_m),
            s6_reject=self._bin_left > 0,
            clamp_extended=bool(pl.cyl_x[0] >= cy.switch_extended_m),
            clamp_retracted=bool(pl.cyl_x[0] <= cy.switch_retracted_m),
            eject_extended=bool(pl.so_x[0] >= ej.switch_extended_m),
            eject_retracted=bool(pl.so_x[0] <= ej.switch_retracted_m),
            motor_ok=not tripped,
            estop_ok=not op.estop,
            pb_start=op.start,
            pb_stop_ok=not op.stop,
            pb_ack=op.ack,
            # Without a bottle in front of them the level sensors read zero.
            level_fill=float(y1[0]) if s2 else float(y1[0] - y1_clean[0]),
            level_check=float(y2[0]) if s3 else float(y2[0] - pl.level[0]),
            level_tank=float(pl.tank_reading(np.ones(1, dtype=bool), self._dt)[0]),
        )
        if self.sensor_hook is not None:
            inputs = self._falsify(inputs, out)
        stuck = {f.sensor.lower(): f.value for f in self._active(FaultKind.SENSOR_STUCK)}
        return replace(inputs, **stuck) if stuck else inputs

    def _falsify(self, inputs: Inputs, out: Outputs) -> Inputs:
        """One hook call per scan with the three values the sensors measure."""
        one = np.ones(1, dtype=bool)
        true = falsify.Readings(
            np.array([inputs.level_fill]), np.array([inputs.level_check]), np.array([inputs.level_tank])
        )
        self.true_readings = (inputs.level_fill, inputs.level_check, inputs.level_tank)
        view = falsify.SensorView(
            t_s=np.array([(self.scans + 1) * self._dt]),
            true=true,
            conveyor=one & out.conveyor_run,
            valve=one & out.fill_valve,
            clamp=one & out.clamp_extend,
            pump=np.array([out.pump_speed]),
            active=one,
        )
        got = falsify.checked(view, self.sensor_hook(view))
        return replace(
            inputs,
            level_fill=float(np.asarray(got.level_fill)[0]),
            level_check=float(np.asarray(got.level_check)[0]),
            level_tank=float(np.asarray(got.level_tank)[0]),
        )


def _check_names() -> None:
    """The field names above must cover the I/O map exactly."""
    # PLC_ALIVE is the Modbus server's business. SIM_ALIVE is a field since J3:
    # the PLC watches it to notice a lost link (F7).
    no_field = {io.PLC_ALIVE.name}
    in_map = {s.name.lower() for s in io.SIGNALS if s.name not in no_field}
    here = {f.name for f in fields(Inputs)} | {f.name for f in fields(Outputs)}
    if in_map != here:
        raise RuntimeError(f"io_map and live disagree on {sorted(in_map ^ here)}")


_check_names()
