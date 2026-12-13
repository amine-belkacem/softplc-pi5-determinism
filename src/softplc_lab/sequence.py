"""Reference PLC program in Python: what the Structured Text will have to do.

It only sees ``Inputs`` and only acts through ``Outputs``, one call per scan.
It drives the line when there is no PLC (live view, J1) and is the reference
the ST program is compared with at J2.

Since J3 it names every fault with its own alarm bit and delay (F4), and
watches SIM_ALIVE for a lost link (F7). The alarms latch until acknowledged.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, IntFlag

import numpy as np

from .live import Inputs, Outputs
from .plant import tank, watermark
from .plant.line import Phase
from .plant.params import LineParams


class Alarm(IntFlag):
    """Bits of the ALARMS register. Append only, like the I/O map."""

    ESTOP = 1 << 0
    MOTOR_TRIP = 1 << 1
    COMM_LOSS = 1 << 2
    TRANSFER_IN = 1 << 3  # S2 never seen
    CLAMP_JAM = 1 << 4  # clamp end switch never reached, out or back
    FILL_TIMEOUT = 1 << 5  # set point never reached
    TRANSFER_OUT = 1 << 6  # S3 never seen
    TO_GATE = 1 << 7  # S4 never seen
    EJECT_JAM = 1 << 8  # reject cylinder end switch never reached
    TO_EXIT = 1 << 9  # S5 never seen
    EXIT_JAM = 1 << 10  # S5 occupied for too long
    VALVE_LEAK = 1 << 11  # the level rises with the valve closed
    SENSOR_STUCK = 1 << 12  # both end switches at once, or a presence sensor where no bottle can be
    # J4: warnings, they do not stop the line
    TANK_HIGH = 1 << 13
    TANK_LOW = 1 << 14


# Alarms that stop the line; the others only warn.
TRIP = Alarm(0x1FFF)


@dataclass(frozen=True)
class AlarmParams:
    """Delays in scans of 10 ms, about 2 to 3 times the longest normal step
    measured over 600 s (docs/PROCESS.md, J3)."""

    transfer_in: int = 300  # longest normal 1.18 s
    clamp: int = 150  # 0.46 s out, 0.55 s back
    fill: int = 400  # 1.72 s
    transfer_out: int = 300  # 1.02 s
    to_gate: int = 200  # 0.77 s
    eject: int = 200  # 0.76 s out, 0.91 s back
    to_exit: int = 200  # 0.77 s
    exit_jam: int = 150  # S5 is on for 0.5 s when a bottle leaves
    comm: int = 10  # SIM_ALIVE standing still, 100 ms (amendment A9)
    sensor: int = 10  # presence sensor on where no bottle can be
    leak_m: float = 0.0015  # level rise during SETTLE, valve closed
    leak_window: int = 5  # scans averaged at each end of the SETTLE sample
    tank_high_m: float = 0.80  # J4 warnings, set point 0.50 m
    tank_low_m: float = 0.20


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

# Steps that wait for a sensor or a switch: their delay and their alarm.
WATCHED = {
    Phase.TRANSFER_IN: ("transfer_in", Alarm.TRANSFER_IN),
    Phase.CLAMP: ("clamp", Alarm.CLAMP_JAM),
    Phase.FILL: ("fill", Alarm.FILL_TIMEOUT),
    Phase.UNCLAMP: ("clamp", Alarm.CLAMP_JAM),
    Phase.TRANSFER_OUT: ("transfer_out", Alarm.TRANSFER_OUT),
    Phase.TO_GATE: ("to_gate", Alarm.TO_GATE),
    Phase.EJECT: ("eject", Alarm.EJECT_JAM),
    Phase.EJECT_BACK: ("eject", Alarm.EJECT_JAM),
    Phase.TO_EXIT: ("to_exit", Alarm.TO_EXIT),
}
# Steps in which a presence sensor cannot see the (only) bottle on the line.
NO_BOTTLE_AT = {
    "s2_fill": (Phase.CHECK, Phase.TO_GATE, Phase.EJECT, Phase.EJECT_BACK, Phase.TO_EXIT),
    "s3_check": (Phase.TRANSFER_IN, Phase.CLAMP, Phase.FILL, Phase.SETTLE, Phase.UNCLAMP,
                 Phase.EJECT, Phase.EJECT_BACK, Phase.TO_EXIT),
    "s4_gate": (Phase.TRANSFER_IN, Phase.CLAMP, Phase.FILL, Phase.SETTLE, Phase.UNCLAMP,
                Phase.TRANSFER_OUT, Phase.CHECK),
}  # fmt: skip


class ReferenceSequence:
    def __init__(
        self,
        params: LineParams,
        setpoint_m: float,
        running: bool = False,
        pump_signal: watermark.PumpSignal | None = None,
        alarm_params: AlarmParams | None = None,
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
        self.a = alarm_params or AlarmParams()
        # ISA-18.2 (J4). An alarm is active while its cause lasts; an event
        # alarm (a step that timed out, a leak found at the end of SETTLE) has
        # no lasting cause and stays active until acknowledged. It is
        # unacknowledged from each new occurrence until the operator
        # acknowledges it (button or SCADA). The ALARMS register is
        # active OR unacknowledged: an acknowledged alarm returns to normal by
        # itself when its cause goes.
        self.alarms = Alarm(0)
        self.active = Alarm(0)
        self.unacked = Alarm(0)
        self._events = Alarm(0)
        self._present_before = Alarm(0)
        self.tank_setpoint_m = params.tank.setpoint_m  # writable from the SCADA
        self._alive_before: int | None = None
        self._alive_still = 0
        self._s5_on = 0
        self._stuck_on = {name: 0 for name in NO_BOTTLE_AT}
        self.bottles: list[Bottle] = []
        self._start_before = False
        self._integral = np.zeros(1)
        self._pump = params.tank.initial_cmd
        self._new_bottle()

    # -- one scan ------------------------------------------------------------

    def _present(self, inp: Inputs) -> Alarm:
        """Alarms whose condition holds on this scan, before the sequence runs."""
        a = self.a
        now = Alarm(0)
        if not inp.estop_ok:
            now |= Alarm.ESTOP
        if not inp.motor_ok:
            now |= Alarm.MOTOR_TRIP
        if inp.sim_alive == self._alive_before:
            self._alive_still += 1
        else:
            self._alive_before, self._alive_still = inp.sim_alive, 0
        if self._alive_still >= a.comm:
            now |= Alarm.COMM_LOSS
        self._s5_on = self._s5_on + 1 if inp.s5_good else 0
        if self._s5_on >= a.exit_jam:
            now |= Alarm.EXIT_JAM
        if inp.level_tank > a.tank_high_m:
            now |= Alarm.TANK_HIGH
        if inp.level_tank < a.tank_low_m:
            now |= Alarm.TANK_LOW
        if (inp.clamp_extended and inp.clamp_retracted) or (inp.eject_extended and inp.eject_retracted):
            now |= Alarm.SENSOR_STUCK
        for name, phases in NO_BOTTLE_AT.items():
            on = getattr(inp, name) and self.phase in phases
            self._stuck_on[name] = self._stuck_on[name] + 1 if on else 0
            if self._stuck_on[name] >= a.sensor:
                now |= Alarm.SENSOR_STUCK
        return now

    def _raise(self, event: Alarm) -> None:
        """An event alarm found by the sequence: active and unacknowledged."""
        self._events |= event
        self.unacked |= event
        self.alarms |= event
        self.mode = Mode.FAULT

    def scan(self, inp: Inputs) -> Outputs:
        self._scan_count += 1
        start_pressed = inp.pb_start and not self._start_before
        self._start_before = inp.pb_start

        present = self._present(inp)
        self.unacked |= present & ~self._present_before
        self._present_before = present
        if inp.pb_ack:
            self.unacked = Alarm(0)
            self._events = Alarm(0)
        self.alarms = present | self._events | self.unacked
        if self.alarms & TRIP:
            self.mode = Mode.FAULT
        elif self.mode is Mode.FAULT:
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
        self.active = present | self._events
        self.alarms = self.active | self.unacked
        return self.outputs()

    def outputs(self) -> Outputs:
        if self.mode not in (Mode.RUNNING, Mode.STOPPING):
            return Outputs(lamp_fault=self.mode is Mode.FAULT, alarms=int(self.alarms))
        return Outputs(
            conveyor_run=self.phase in CONVEYOR_PHASES,
            fill_valve=self.phase == Phase.FILL,
            clamp_extend=self.phase in CLAMPED_PHASES,
            eject_extend=self.phase == Phase.EJECT,
            pump_speed=self._pump,
            lamp_run=True,
            alarms=int(self.alarms),
        )

    # -- tank level loop -----------------------------------------------------

    def _level_loop(self, inp: Inputs) -> None:
        tp = self.p.tank
        y = np.array([inp.level_tank])
        cmd, self._integral = tank.pi_scan(
            y, self.tank_setpoint_m, self._integral, tp, self.p.plc.scan_s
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
        self._leak = [0.0, 0.0]  # sum of the first and of the last leak_window SETTLE samples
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
        self._leak = [0.0, 0.0]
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
            w = self.a.leak_window
            if pl.settle_sample_from < self._scans <= pl.settle_sample_from + w:
                self._leak[0] += y1
            if self._scans > pl.settle_scans - w:
                self._leak[1] += y1
            if self._scans >= pl.settle_scans:
                # Valve closed, bottle clamped: the level must stay flat.
                if (self._leak[1] - self._leak[0]) / w > self.a.leak_m:
                    self._raise(Alarm.VALVE_LEAK)
                self._leak = [0.0, 0.0]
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

        watched = WATCHED.get(phase)
        if watched is not None and self._scans >= getattr(self.a, watched[0]):
            self._raise(watched[1])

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
