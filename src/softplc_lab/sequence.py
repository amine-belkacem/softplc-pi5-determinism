"""Reference PLC program in Python: what the Structured Text will have to do.

It only sees ``Inputs`` and only acts through ``Outputs``, one call per scan.
It drives the line when there is no PLC (live view, J1) and is the reference
the ST program is compared with at J2.

It is not the full J3 program: any blocked step ends in one general fault
after the phase timeout. Naming each fault within its own delay (F4) is the
job of the ST watchdogs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

import numpy as np

from .live import Inputs, Outputs
from .plant import tank, watermark
from .plant.line import Phase
from .plant.params import LineParams


class Mode(Enum):
    STOPPED = "stopped"
    RUNNING = "running"
    STOPPING = "stopping"  # finishes the bottle on the line, then stops
    FAULT = "fault"


@dataclass(frozen=True)
class Bottle:
    """What the PLC knows about a finished bottle. Same names as the batch columns."""

    f1_transfer_s: float
    f2_stroke_s: float
    f3_fill_s: float
    f4_slope_m_s: float
    f5_sensor_gap_m: float
    f6_level_std_m: float
    t1_tank_level_m: float
    t2_pump_cmd: float
    s1_check_level_m: float
    s2_rejected: bool
    interrupted: bool  # a stop in the middle: the durations mean nothing


CONVEYOR_PHASES = (Phase.TRANSFER_IN, Phase.TRANSFER_OUT, Phase.TO_GATE, Phase.TO_EXIT)
CLAMPED_PHASES = (Phase.CLAMP, Phase.FILL, Phase.SETTLE)


class ReferenceSequence:
    def __init__(
        self,
        params: LineParams,
        setpoint_m: float,
        running: bool = False,
        pump_signal: watermark.PumpSignal | None = None,
    ) -> None:
        if params.tank is None or params.sorting is None:
            raise ValueError("the sequence drives the whole line: tank and sorting are needed")
        self.p = params
        # F17: optional signal added to the pump command after the PI. Its clock
        # counts every scan, like the batch engine's (time of scan k = k * dt).
        self.pump_signal = pump_signal
        self.signal_asked: float | None = None  # last value asked, None before the first
        self._scan_count = 0
        self.setpoint_m = setpoint_m
        self.mode = Mode.RUNNING if running else Mode.STOPPED
        self.bottles: list[Bottle] = []
        self._start_before = False
        self._integral = np.zeros(1)
        self._pump = params.tank.initial_cmd
        self._new_bottle()

    # -- one scan ------------------------------------------------------------

    def scan(self, inp: Inputs) -> Outputs:
        self._scan_count += 1
        healthy = inp.estop_ok and inp.motor_ok
        start_pressed = inp.pb_start and not self._start_before
        self._start_before = inp.pb_start

        if not healthy:
            self.mode = Mode.FAULT
        elif self.mode is Mode.FAULT:
            if inp.pb_ack:
                self.mode = Mode.STOPPED
        elif self.mode is Mode.STOPPED:
            if start_pressed and inp.pb_stop_ok:
                self._resume()
                self.mode = Mode.RUNNING
        elif not inp.pb_stop_ok:
            self.mode = Mode.STOPPING

        if self.mode in (Mode.RUNNING, Mode.STOPPING):
            self._level_loop(inp)
            self._sequence(inp)
        return self.outputs()

    def outputs(self) -> Outputs:
        if self.mode not in (Mode.RUNNING, Mode.STOPPING):
            return Outputs(lamp_fault=self.mode is Mode.FAULT)
        return Outputs(
            conveyor_run=self.phase in CONVEYOR_PHASES,
            fill_valve=self.phase == Phase.FILL,
            clamp_extend=self.phase in CLAMPED_PHASES,
            eject_extend=self.phase == Phase.EJECT,
            pump_speed=self._pump,
            lamp_run=True,
        )

    # -- tank level loop -----------------------------------------------------

    def _level_loop(self, inp: Inputs) -> None:
        tp = self.p.tank
        y = np.array([inp.level_tank])
        cmd, self._integral = tank.pi_scan(
            y, tp.setpoint_m, self._integral, tp, self.p.plc.scan_s
        )
        if self.pump_signal is not None:
            t = np.array([self._scan_count * self.p.plc.scan_s])
            asked = watermark.evaluate(self.pump_signal, t)
            self.signal_asked = float(asked[0])
            cmd = watermark.apply(cmd, asked)
        self._pump = float(cmd[0])
        self._tank_n += 1
        self._tank_y += inp.level_tank
        self._tank_u += self._pump

    # -- bottle sequence -----------------------------------------------------

    def _new_bottle(self) -> None:
        self._go(Phase.TRANSFER_IN)
        self._f1 = self._f2 = self._f3 = self._f4 = math.nan
        self._interrupted = False
        self._reject = False
        self._check_level = math.nan
        self._tank_n, self._tank_y, self._tank_u = 0, 0.0, 0.0
        self._fit = [0.0] * 5  # n, sum t, sum y, sum t2, sum t y
        self._settle = [0.0] * 3  # n, sum d, sum d2
        self._check = [0.0] * 2  # n, sum y

    def _go(self, phase: int) -> None:
        self.phase = phase
        self._scans = 0

    def _resume(self) -> None:
        """Restart after a stop. The clamp let go, so a fill starts from the clamp again."""
        if self.phase == Phase.TRANSFER_IN and self._scans == 0:
            return  # clean start, nothing was interrupted
        self._interrupted = True
        self._settle = [0.0] * 3
        self._check = [0.0] * 2
        self._go(Phase.CLAMP if self.phase in CLAMPED_PHASES else self.phase)

    def _sequence(self, inp: Inputs) -> None:
        pl = self.p.plc
        self._scans += 1
        t = self._scans * pl.scan_s
        sp = self.setpoint_m
        y1 = inp.level_fill
        phase = self.phase

        if phase == Phase.TRANSFER_IN:
            if inp.s2_fill:
                self._f1 = t
                return self._go(Phase.CLAMP)
        elif phase == Phase.CLAMP:
            if inp.clamp_extended:
                self._f2 = t
                return self._go(Phase.FILL)
        elif phase == Phase.FILL:
            if self._scans > pl.slope_skip_scans:
                for i, term in enumerate((1.0, t, y1, t * t, t * y1)):
                    self._fit[i] += term
            if y1 >= sp:
                self._f3 = t
                n, st, sy, stt, sty = self._fit
                if n >= 5:
                    self._f4 = (n * sty - st * sy) / (n * stt - st**2)
                return self._go(Phase.SETTLE)
        elif phase == Phase.SETTLE:
            if self._scans > pl.settle_sample_from:
                d = y1 - sp
                for i, term in enumerate((1.0, d, d * d)):
                    self._settle[i] += term
            if self._scans >= pl.settle_scans:
                return self._go(Phase.UNCLAMP)
        elif phase == Phase.UNCLAMP:
            if inp.clamp_retracted:
                return self._go(Phase.TRANSFER_OUT)
        elif phase == Phase.TRANSFER_OUT:
            if inp.s3_check:
                return self._go(Phase.CHECK)
        elif phase == Phase.CHECK:
            self._check[0] += 1.0
            self._check[1] += inp.level_check
            if self._scans >= pl.check_scans:
                so = self.p.sorting
                self._check_level = self._check[1] / self._check[0]
                self._reject = abs(self._check_level - (sp + so.in_flight_m)) > so.tolerance_m
                return self._go(Phase.TO_GATE)
        elif phase == Phase.TO_GATE:
            if inp.s4_gate:
                return self._go(Phase.EJECT if self._reject else Phase.TO_EXIT)
        elif phase == Phase.EJECT:
            if inp.eject_extended:
                return self._go(Phase.EJECT_BACK)
        elif phase == Phase.EJECT_BACK:
            if inp.eject_retracted:
                return self._finish()
        elif phase == Phase.TO_EXIT and inp.s5_good:
            return self._finish()

        if self._scans >= pl.phase_timeout_scans:
            self.mode = Mode.FAULT

    def _finish(self) -> None:
        n, s, ss = self._settle
        if n >= 2:
            mean = s / n
            gap = (mean + self.setpoint_m) - self._check_level
            std = math.sqrt(max((ss - n * mean**2) / (n - 1.0), 0.0))
        else:
            gap = std = math.nan
        self.bottles.append(
            Bottle(
                f1_transfer_s=self._f1,
                f2_stroke_s=self._f2,
                f3_fill_s=self._f3,
                f4_slope_m_s=self._f4,
                f5_sensor_gap_m=gap,
                f6_level_std_m=std,
                t1_tank_level_m=self._tank_y / self._tank_n,
                t2_pump_cmd=self._tank_u / self._tank_n,
                s1_check_level_m=self._check_level,
                s2_rejected=self._reject,
                interrupted=self._interrupted,
            )
        )
        if self.mode is Mode.STOPPING:
            self.mode = Mode.STOPPED
        self._new_bottle()
