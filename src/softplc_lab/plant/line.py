"""Vectorised bottling line: N independent lines advanced together, one PLC scan per step.

Each step does two things, in this order, for every line at once:

1. physics over one scan period with the actuator outputs of the previous
   scan (conveyor, cylinder, valve, level, sensors);
2. one scan of the PLC program: read the sensors, move the sequence on,
   accumulate the per-cycle features.

The PLC part (``_plc_scan``) is the Python reference of the Structured Text
function block FB_CycleFeatures. The two must compute the same features, and
a test will compare them once the ST version exists.

Linear first-order parts (conveyor motor, cylinder, valve, sensor lag) are
integrated with their exact zero-order-hold solution, not with Euler. The
cylinder time constant m / b is about 2 ms, five times shorter than the
10 ms scan, and Euler would simply blow up there.

The plant only exposes what the PLC sees through ``f*`` columns. The
``true_*`` columns and the parameter columns are ground truth for the
evaluation and must never be fed to a detector.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from . import cylinder, falsify, rng, tank, watermark
from .drift import DriftKind, LineSpec, health_fraction
from .params import LineParams


@dataclass(frozen=True)
class Commands:
    """Actuator outputs, one value per line. Everything at 0 is the safe state."""

    conveyor: np.ndarray
    valve: np.ndarray
    clamp: np.ndarray
    eject: np.ndarray
    pump: np.ndarray | None = None  # only with the tank


@dataclass(frozen=True)
class Motion:
    """Positions before the scan, to find where a switch was crossed."""

    pos_prev: np.ndarray
    cyl_prev: np.ndarray


class Phase:
    TRANSFER_IN = 0
    CLAMP = 1
    FILL = 2
    SETTLE = 3
    UNCLAMP = 4
    TRANSFER_OUT = 5
    CHECK = 6
    # Sorting station, only when LineParams.sorting is set
    TO_GATE = 7
    EJECT = 8
    EJECT_BACK = 9
    TO_EXIT = 10


TRACE_STEPS = 10  # one trace sample every 10 scans of 10 ms

FEATURE_COLUMNS = (
    "f1_transfer_s",  # entry to filling-station sensor, PLC-measured
    "f2_stroke_s",  # clamp command to extended switch, PLC-measured
    "f3_fill_s",  # valve open to level set point, PLC-measured
    "f4_slope_m_s",  # least-squares slope of the level during filling
    "f5_sensor_gap_m",  # filling sensor mean (settled) minus check sensor mean
    "f6_level_std_m",  # filling sensor standard deviation while settled
)

TRUTH_COLUMNS = (
    "true_transfer_s",
    "true_stroke_s",
    "true_fill_s",
    "cylinder_mult",
    "conveyor_mult",
    "valve_mult",
    "sensor_offset_m",
    "sensor_sigma_m",
    "pressure_pa",
    "setpoint_m",
    "cycles_since_restart",
    "cycle_start_s",
    "cycle_duration_s",
    "timeout",
)

COLUMNS = FEATURE_COLUMNS + TRUTH_COLUMNS

# Only present when LineParams.tank is set. COLUMNS itself never changes, so
# datasets written without the tank keep their schema.
TANK_FEATURE_COLUMNS = (
    "t1_tank_level_m",  # tank level sensor, mean over the cycle, PLC-measured
    "t2_pump_cmd",  # pump command, mean over the cycle, PLC output
)

TANK_TRUTH_COLUMNS = (
    "true_tank_level_m",  # at the end of the cycle
    "tank_pumped_m3",  # over the cycle
    "tank_drawn_m3",  # into the bottle, over the cycle
    "tank_overflow_m3",  # spilled over the cycle
    "tank_dry_s",  # time the tank could not give the whole draw, over the cycle
)

TANK_COLUMNS = TANK_FEATURE_COLUMNS + TANK_TRUTH_COLUMNS

# Only present when LineParams.sorting is set.
SORTING_FEATURE_COLUMNS = (
    "s1_check_level_m",  # check sensor, mean at the check station, PLC-measured
    "s2_rejected",  # 1 if the PLC decided to reject the bottle
)

SORTING_TRUTH_COLUMNS = (
    "true_level_m",  # liquid level in the finished bottle
    "true_bad",  # 1 if that level is outside the tolerance
    "true_in_bin",  # 1 if the bottle physically fell into the reject bin
    "foam_m",  # false height the filling sensor read because of foam
)

SORTING_COLUMNS = SORTING_FEATURE_COLUMNS + SORTING_TRUTH_COLUMNS


@dataclass(frozen=True)
class BatchResult:
    """Per-cycle records, shape (n_lines, max cycles), NaN after each line's end.

    ``trace``, only when asked for: 100 ms samples, shape (n_lines, n_samples),
    NaN once a line has finished.
    """

    specs: tuple[LineSpec, ...]
    columns: dict[str, np.ndarray]
    trace: dict[str, np.ndarray] | None = None

    def line(self, i: int) -> dict[str, np.ndarray]:
        n = self.specs[i].n_cycles
        return {name: values[i, :n] for name, values in self.columns.items()}


def _crossing_fraction(prev: np.ndarray, new: np.ndarray, threshold: float | np.ndarray):
    """Where a signal crossed a threshold inside the last step, in [0, 1]."""
    span = new - prev
    with np.errstate(divide="ignore", invalid="ignore"):
        frac = np.where(span != 0.0, (threshold - prev) / span, 1.0)
    return np.clip(frac, 0.0, 1.0)


class _BatchLine:
    def __init__(
        self,
        specs: Sequence[LineSpec],
        params: LineParams,
        sensor_hook: falsify.SensorHook | None = None,
        trace: bool = False,
        pump_signal: watermark.PumpSignal | None = None,
    ) -> None:
        if pump_signal is not None and params.tank is None:
            raise ValueError("a pump signal needs the buffer tank (LineParams.tank)")
        self.pump_signal = pump_signal
        if sensor_hook is not None and params.sorting is None:
            # The per-bottle truth of F15 (true level, accepted or rejected) is
            # the sorting station's columns: without it there is no decision.
            raise ValueError("a sensor hook needs the sorting station (LineParams.sorting)")
        self.sensor_hook = sensor_hook
        self._trace: dict[str, list] | None = {} if trace else None
        self.p = params
        self.specs = tuple(specs)
        n = len(self.specs)
        self.n = n

        self.seed = np.array([s.seed for s in self.specs], dtype=np.uint64)
        self.target = np.array([s.n_cycles for s in self.specs], dtype=np.int64)
        self.kind = np.array([int(s.kind) for s in self.specs], dtype=np.int64)
        self.onset = np.array([s.onset for s in self.specs], dtype=np.int64)
        self.life = np.array([s.life for s in self.specs], dtype=np.int64)
        self.shape = np.array([int(s.shape) for s in self.specs], dtype=np.int64)
        self.severity = np.array([s.severity for s in self.specs], dtype=np.float64)

        max_cycles = int(self.target.max()) if n else 0
        self.tank = params.tank
        self.sorting = params.sorting
        columns = (
            COLUMNS
            + (TANK_COLUMNS if self.tank is not None else ())
            + (SORTING_COLUMNS if self.sorting is not None else ())
        )
        self.out = {c: np.full((n, max_cycles), np.nan, dtype=np.float32) for c in columns}
        if self.tank is not None:
            self._init_tank()
        if self.sorting is not None:
            self._init_sorting()

        z = np.zeros(n)
        zi = np.zeros(n, dtype=np.int64)
        # Sequence state
        self.phase = zi.copy()
        self.scan = zi.copy()  # scans spent in the current phase
        self.step_in_cycle = zi.copy()
        self.cycle = zi.copy()
        self.done = self.target == 0
        self.steps = 0  # scans since the start, the same for every line
        self.op_time = z.copy()
        self.cycle_start = z.copy()
        # Physics state
        self.conv_v = z.copy()
        self.pos = z.copy()
        self.cyl_x = z.copy()
        self.cyl_v = z.copy()
        self.since_cmd = np.full(n, 1e9)  # long ago: cylinder at rest, retracted
        self.clamp_prev = np.zeros(n, dtype=bool)
        # Discrete faults (live.py); zero here, so they change nothing in a batch.
        self.clamp_jam_n = z.copy()  # extra dry friction, newtons
        self.valve_leak = z.copy()  # share of the full flow that passes a closed valve
        self.valve = z.copy()
        self.level = z.copy()
        self.level_f = z.copy()
        self.y1_clean_prev = z.copy()
        # Per-cycle draws and drifted parameters
        self.cyl_mult = np.ones(n)
        self.conv_mult = np.ones(n)
        self.valve_mult = np.ones(n)
        self.offset1 = z.copy()  # total false height read by the filling sensor
        self.drift_offset1 = z.copy()  # the part of it due to sensor fouling
        self.sigma1 = np.full(n, params.fill.sensor_sigma_m)
        self.pressure_dev = z.copy()
        self.pressure = np.full(n, params.nuisances.pressure_pa)
        self.recipe = zi.copy()
        self.since_restart = zi.copy()
        self.warmup = np.ones(n)
        self.slip_in = np.ones(n)
        self.slip_out = np.ones(n)
        self.coulomb = np.ones(n)
        self.dead_time = np.full(n, params.cylinder.dead_time_s)
        # Feature accumulators
        self._reset_accumulators(np.ones(n, dtype=bool))

        self._start_cycle(~self.done)

    # -- cycle boundaries ----------------------------------------------------

    def _reset_accumulators(self, m: np.ndarray) -> None:
        for name in ("f1", "f2", "f3", "f4", "true_transfer", "true_stroke", "true_fill"):
            arr = getattr(self, name, None)
            if arr is None:
                arr = np.full(self.n, np.nan)
                setattr(self, name, arr)
            arr[m] = np.nan
        for name in ("sl_n", "sl_t", "sl_y", "sl_tt", "sl_ty", "st_n", "st_s", "st_ss"):
            arr = getattr(self, name, None)
            if arr is None:
                arr = np.zeros(self.n)
                setattr(self, name, arr)
            arr[m] = 0.0
        for name in ("ck_n", "ck_s"):
            arr = getattr(self, name, None)
            if arr is None:
                arr = np.zeros(self.n)
                setattr(self, name, arr)
            arr[m] = 0.0
        tmo = getattr(self, "timed_out", None)
        if tmo is None:
            self.timed_out = np.zeros(self.n, dtype=bool)
        else:
            tmo[m] = False

    def _start_cycle(self, m: np.ndarray) -> None:
        if not m.any():
            return
        p = self.p
        nz = p.nuisances
        idx = np.nonzero(m)[0]
        c = self.cycle[idx]
        seed = self.seed[idx]
        kind = self.kind[idx]

        f = health_fraction(c, self.onset[idx], self.life[idx], self.shape[idx])
        sev = self.severity[idx]
        self.cyl_mult[idx] = np.where(kind == DriftKind.CYLINDER_WEAR, 1.0 + (sev - 1.0) * f, 1.0)
        self.conv_mult[idx] = np.where(
            kind == DriftKind.CONVEYOR_FRICTION, 1.0 + (sev - 1.0) * f, 1.0
        )
        self.valve_mult[idx] = np.where(kind == DriftKind.VALVE_FLOW, 1.0 + (sev - 1.0) * f, 1.0)
        fouling = kind == DriftKind.SENSOR_FOULING
        self.drift_offset1[idx] = np.where(fouling, sev * f, 0.0)
        self.offset1[idx] = self.drift_offset1[idx]
        self.sigma1[idx] = p.fill.sensor_sigma_m * np.where(
            fouling, 1.0 + nz.sensor_fouling_noise_gain * f, 1.0
        )

        if self.sorting is not None:
            self._start_sorting(idx, seed, c)

        if p.noisy:
            phi = math.exp(-1.0 / nz.pressure_tau_cycles)
            eps = rng.normal(seed, c, 0, rng.Stream.PRESSURE)
            sig = nz.pressure_rel_sigma
            dev = np.where(
                c == 0, sig * eps, phi * self.pressure_dev[idx] + math.sqrt(1 - phi**2) * sig * eps
            )
            self.pressure_dev[idx] = dev

            u_recipe = rng.uniform(seed, c, 0, rng.Stream.RECIPE)
            toggle = (c > 0) & (u_recipe < nz.recipe_change_prob)
            n_recipes = len(p.fill.recipes_m)
            self.recipe[idx] = np.where(c == 0, 0, (self.recipe[idx] + toggle) % n_recipes)

            u_stop = rng.uniform(seed, c, 0, rng.Stream.STOP)
            restart = (c == 0) | (u_stop < nz.stop_prob)
            self.since_restart[idx] = np.where(restart, 0, self.since_restart[idx] + 1)
            self.warmup[idx] = 1.0 + nz.warmup_amplitude * np.exp(
                -self.since_restart[idx] / nz.warmup_tau_cycles
            )

            cv = p.conveyor
            self.slip_in[idx] = 1.0 + cv.slip_sigma * rng.normal(seed, c, 0, rng.Stream.SLIP_IN)
            self.slip_out[idx] = 1.0 + cv.slip_sigma * rng.normal(seed, c, 0, rng.Stream.SLIP_OUT)
            cy = p.cylinder
            self.coulomb[idx] = 1.0 + cy.coulomb_sigma * rng.normal(seed, c, 0, rng.Stream.COULOMB)
            u_dead = rng.uniform(seed, c, 0, rng.Stream.DEAD_TIME)
            self.dead_time[idx] = cy.dead_time_s + cy.dead_time_half_range_s * (2.0 * u_dead - 1.0)
        else:
            self.since_restart[idx] = np.where(c == 0, 0, self.since_restart[idx] + 1)
        self.pressure[idx] = nz.pressure_pa * (1.0 + self.pressure_dev[idx])

        # A new, empty bottle arrives at the entry.
        self.phase[idx] = Phase.TRANSFER_IN
        self.scan[idx] = 0
        self.step_in_cycle[idx] = 0
        self.pos[idx] = 0.0
        self.level[idx] = 0.0
        self.level_f[idx] = 0.0
        self.y1_clean_prev[idx] = self.offset1[idx]
        self.cycle_start[idx] = self.op_time[idx]
        self._reset_accumulators(m)
        if self.tank is not None:
            # The tank itself carries over from bottle to bottle; only the
            # per-cycle sums start again.
            for arr in self._tank_sums:
                arr[m] = 0.0

    def _finish_cycle(self, m: np.ndarray) -> None:
        if not m.any():
            return
        idx = np.nonzero(m)[0]
        c = self.cycle[idx]
        sp = np.asarray(self.p.fill.recipes_m)[self.recipe[idx]]

        with np.errstate(invalid="ignore", divide="ignore"):
            st_n = self.st_n[idx]
            mean1_dev = self.st_s[idx] / st_n
            var1 = (self.st_ss[idx] - st_n * mean1_dev**2) / (st_n - 1.0)
            mean2 = self.ck_s[idx] / self.ck_n[idx]
        f5 = (mean1_dev + sp) - mean2
        f6 = np.sqrt(np.maximum(var1, 0.0))

        values = {
            "f1_transfer_s": self.f1[idx],
            "f2_stroke_s": self.f2[idx],
            "f3_fill_s": self.f3[idx],
            "f4_slope_m_s": self.f4[idx],
            "f5_sensor_gap_m": f5,
            "f6_level_std_m": f6,
            "true_transfer_s": self.true_transfer[idx],
            "true_stroke_s": self.true_stroke[idx],
            "true_fill_s": self.true_fill[idx],
            "cylinder_mult": self.cyl_mult[idx],
            "conveyor_mult": self.conv_mult[idx],
            "valve_mult": self.valve_mult[idx],
            "sensor_offset_m": self.drift_offset1[idx],
            "sensor_sigma_m": self.sigma1[idx],
            "pressure_pa": self.pressure[idx],
            "setpoint_m": sp,
            "cycles_since_restart": self.since_restart[idx],
            "cycle_start_s": self.cycle_start[idx],
            "cycle_duration_s": self.op_time[idx] - self.cycle_start[idx],
            "timeout": self.timed_out[idx],
        }
        if self.tank is not None:
            n_scans = self.tk_n[idx]
            values.update(
                {
                    "t1_tank_level_m": self.tk_y_sum[idx] / n_scans,
                    "t2_pump_cmd": self.tk_u_sum[idx] / n_scans,
                    "true_tank_level_m": self.tk_level[idx],
                    "tank_pumped_m3": self.tk_pumped[idx],
                    "tank_drawn_m3": self.tk_drawn[idx],
                    "tank_overflow_m3": self.tk_overflow[idx],
                    "tank_dry_s": self.tk_dry_s[idx],
                }
            )
        if self.sorting is not None:
            level = self.level[idx]
            target = sp + self.sorting.in_flight_m
            values.update(
                {
                    "s1_check_level_m": mean2,
                    "s2_rejected": self.so_reject[idx],
                    "true_level_m": level,
                    "true_bad": np.abs(level - target) > self.sorting.tolerance_m,
                    "true_in_bin": self.so_in_bin[idx],
                    "foam_m": self.so_foam[idx],
                }
            )
        for name, v in values.items():
            self.out[name][idx, c] = v

        self.cycle[idx] += 1
        finished = np.zeros(self.n, dtype=bool)
        finished[idx] = self.cycle[idx] >= self.target[idx]
        self.done |= finished
        self._start_cycle(m & ~finished)

    # -- one scan ------------------------------------------------------------

    def commands(self) -> Commands:
        """Actuator outputs of the PLC sequence, from the phase it is in."""
        act = ~self.done
        ph = self.phase
        return Commands(
            conveyor=act
            & (
                (ph == Phase.TRANSFER_IN)
                | (ph == Phase.TRANSFER_OUT)
                | (ph == Phase.TO_GATE)
                | (ph == Phase.TO_EXIT)
            ),
            valve=act & (ph == Phase.FILL),
            clamp=(ph == Phase.CLAMP) | (ph == Phase.FILL) | (ph == Phase.SETTLE),
            eject=ph == Phase.EJECT,
            pump=self.tk_cmd if self.tank is not None else None,
        )

    def physics(self, cmd: Commands, act: np.ndarray) -> Motion:
        """Advance the process by one scan under the given actuator outputs."""
        p = self.p
        dt = p.plc.scan_s

        cv = p.conveyor
        slip = np.where(self.pos < cv.distance_in_m, self.slip_in, self.slip_out)
        v_target = cv.free_speed_m_s * (1.0 - cv.load_ratio * self.conv_mult) * slip
        v_ss = np.where(cmd.conveyor, np.maximum(v_target, 0.0), 0.0)
        a = math.exp(-dt / cv.motor_tau_s)
        pos_prev = self.pos.copy()
        self.pos += v_ss * dt + (self.conv_v - v_ss) * cv.motor_tau_s * (1.0 - a)
        self.conv_v = v_ss + (self.conv_v - v_ss) * a

        cy = p.cylinder
        # The solenoid dead time restarts each time the command changes.
        self.since_cmd = np.where(cmd.clamp != self.clamp_prev, 0.0, self.since_cmd)
        self.clamp_prev = cmd.clamp
        active = np.clip(self.since_cmd + dt - self.dead_time, 0.0, dt)
        self.since_cmd += dt
        dry = cy.coulomb_n * self.coulomb * (1.0 + 0.5 * (self.cyl_mult - 1.0)) + self.clamp_jam_n
        x_prev = self.cyl_x
        self.cyl_x, self.cyl_v = cylinder.advance(
            self.cyl_x,
            self.cyl_v,
            cmd.clamp,
            active,
            self.pressure,
            dry,
            self.cyl_mult * self.warmup,
            cy,
        )
        if self.sorting is not None:
            self._eject_physics(cmd.eject, dt)

        fl = p.fill
        u = np.where(cmd.valve, 1.0, 0.0)
        av = math.exp(-dt / fl.valve_tau_s)
        open_integral = u * dt + (self.valve - u) * fl.valve_tau_s * (1.0 - av)
        self.valve = u + (self.valve - u) * av
        rate = fl.level_rate_m_s * self.valve_mult * np.sqrt(self.pressure / p.nuisances.pressure_pa)
        rise = self._into_bottle(rate * (open_integral + self.valve_leak * dt))
        if self.tank is not None:
            rise = self._tank_physics(rise, cmd.pump, act, dt)
        self.level += rise
        self.level_f = self.level + (self.level_f - self.level) * math.exp(-dt / fl.sensor_tau_s)
        return Motion(pos_prev, x_prev)

    def _into_bottle(self, rise: np.ndarray) -> np.ndarray:
        """The batch sequence only opens the valve over a bottle: nothing is lost."""
        return rise

    def level_readings(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(filling sensor, the same without noise, check sensor)."""
        fl = self.p.fill
        y1_clean = self.level_f + self.offset1
        if not self.p.noisy:
            return y1_clean, y1_clean, self.level + fl.check_offset_m
        sic = self.step_in_cycle
        y1 = y1_clean + self.sigma1 * rng.normal(self.seed, self.cycle, sic, rng.Stream.Y1_NOISE)
        y2 = (
            self.level
            + fl.check_offset_m
            + fl.check_sigma_m * rng.normal(self.seed, self.cycle, sic, rng.Stream.Y2_NOISE)
        )
        return y1, y1_clean, y2

    def step(self) -> None:
        dt = self.p.plc.scan_s
        act = ~self.done
        ph = self.phase

        # 1. Physics over one scan, with the outputs set by the previous scan.
        cmd = self.commands()
        moved = self.physics(cmd, act)
        y1, y1_clean, y2 = self.level_readings()
        yt = self.tank_reading(act, dt) if self.tank is not None else None
        self.steps += 1

        # 2. What the PLC receives (F15). y1_clean is ground truth for the
        # true fill time, so the hook never touches it.
        true = falsify.Readings(y1, y2, yt if yt is not None else np.full(self.n, np.nan))
        got = true
        if self.sensor_hook is not None:
            view = falsify.SensorView(
                t_s=np.full(self.n, self.steps * dt),
                true=true,
                conveyor=cmd.conveyor,
                valve=cmd.valve,
                clamp=cmd.clamp,
                pump=cmd.pump if cmd.pump is not None else np.full(self.n, np.nan),
                active=act,
            )
            got = falsify.checked(view, self.sensor_hook(view))
            y1, y2 = np.asarray(got.level_fill, float), np.asarray(got.level_check, float)
            if yt is not None:
                yt = np.asarray(got.level_tank, float)

        self.step_in_cycle += act
        self.scan += act
        self.op_time += np.where(act, dt, 0.0)

        # 3. One PLC scan. The level loop runs first so that the scan that
        # closes a cycle is counted in that cycle's tank sums.
        if self.tank is not None:
            self._tank_plc_scan(act, dt, yt)
        self._plc_scan(act, ph.copy(), moved.pos_prev, moved.cyl_prev, y1, y1_clean, y2)
        # A line that just started a new bottle keeps the reset value.
        self.y1_clean_prev = np.where(self.step_in_cycle == 0, self.offset1, y1_clean)
        if self._trace is not None and self.steps % TRACE_STEPS == 0:
            self._trace_sample(cmd, act, true, got)

    def _plc_scan(self, act, ph, pos_prev, x_prev, y1, y1_clean, y2) -> None:
        p = self.p
        dt = p.plc.scan_s
        pl = p.plc
        timeout = self.scan >= pl.phase_timeout_scans
        sp = np.asarray(p.fill.recipes_m)[self.recipe]
        t_scan = self.scan * dt

        # Transfer in: wait for the presence sensor at the filling station.
        m = act & (ph == Phase.TRANSFER_IN)
        hit = m & (self.pos >= p.conveyor.distance_in_m)
        frac = _crossing_fraction(pos_prev, self.pos, p.conveyor.distance_in_m)
        self.f1 = np.where(hit, t_scan, self.f1)
        self.true_transfer = np.where(hit, (self.scan - 1 + frac) * dt, self.true_transfer)
        self._leave(m & (hit | timeout), m & timeout & ~hit, Phase.CLAMP)

        # Clamp: wait for the extended end-of-stroke switch.
        m = act & (ph == Phase.CLAMP)
        hit = m & (self.cyl_x >= p.cylinder.switch_extended_m)
        frac = _crossing_fraction(x_prev, self.cyl_x, p.cylinder.switch_extended_m)
        self.f2 = np.where(hit, t_scan, self.f2)
        self.true_stroke = np.where(hit, (self.scan - 1 + frac) * dt, self.true_stroke)
        self._leave(m & (hit | timeout), m & timeout & ~hit, Phase.FILL)

        # Fill: least-squares sums of the level, close at the set point.
        m = act & (ph == Phase.FILL)
        sample = m & (self.scan > pl.slope_skip_scans)
        w = sample.astype(np.float64)
        self.sl_n += w
        self.sl_t += w * t_scan
        self.sl_y += w * y1
        self.sl_tt += w * t_scan * t_scan
        self.sl_ty += w * t_scan * y1
        crossed_clean = m & np.isnan(self.true_fill) & (y1_clean >= sp)
        frac = _crossing_fraction(self.y1_clean_prev, y1_clean, sp)
        self.true_fill = np.where(crossed_clean, (self.scan - 1 + frac) * dt, self.true_fill)
        hit = m & (y1 >= sp)
        self.f3 = np.where(hit, t_scan, self.f3)
        with np.errstate(invalid="ignore", divide="ignore"):
            den = self.sl_n * self.sl_tt - self.sl_t**2
            slope = (self.sl_n * self.sl_ty - self.sl_t * self.sl_y) / den
        leaving = m & (hit | timeout)
        self.f4 = np.where(leaving & (self.sl_n >= 5), slope, self.f4)
        self._leave(leaving, m & timeout & ~hit, Phase.SETTLE)

        # Settle: level statistics on the second half, relative to the set point.
        m = act & (ph == Phase.SETTLE)
        sample = (m & (self.scan > pl.settle_sample_from)).astype(np.float64)
        dev = y1 - sp
        self.st_n += sample
        self.st_s += sample * dev
        self.st_ss += sample * dev * dev
        self._leave(m & (self.scan >= pl.settle_scans), None, Phase.UNCLAMP)

        # Unclamp: wait for the retracted switch before moving the bottle.
        m = act & (ph == Phase.UNCLAMP)
        hit = m & (self.cyl_x <= p.cylinder.switch_retracted_m)
        self._leave(m & (hit | timeout), m & timeout & ~hit, Phase.TRANSFER_OUT)

        # Transfer out: wait for the check-station sensor.
        m = act & (ph == Phase.TRANSFER_OUT)
        hit = m & (self.pos >= p.conveyor.distance_in_m + p.conveyor.distance_out_m)
        self._leave(m & (hit | timeout), m & timeout & ~hit, Phase.CHECK)

        # Check: average the independent level sensor, then close the cycle.
        m = act & (ph == Phase.CHECK)
        w = m.astype(np.float64)
        self.ck_n += w
        self.ck_s += w * y2
        checked = m & (self.scan >= pl.check_scans)
        if self.sorting is None:
            self._finish_cycle(checked)
        else:
            self._sorting_plc_scan(act, ph, checked, sp, timeout)

    def _leave(self, m, timed_out, next_phase: int) -> None:
        if timed_out is not None:
            self.timed_out |= timed_out
        self.phase = np.where(m, next_phase, self.phase)
        self.scan = np.where(m, 0, self.scan)

    # -- buffer tank (only when LineParams.tank is set) ----------------------

    def _init_tank(self) -> None:
        tp = self.tank
        n = self.n
        self.tk_level = np.full(n, tp.initial_level_m)
        self.tk_level_f = self.tk_level.copy()  # sensor state, starts settled
        self.tk_speed = np.full(n, tp.initial_cmd)
        self.tk_cmd = np.full(n, tp.initial_cmd)
        # u = Kp (e + I / Ti) with e = 0 at start, so I = Ti u0 / Kp.
        self.tk_integral = np.full(n, tp.ti_s * tp.initial_cmd / tp.kp_per_m)
        self.tk_scan = np.zeros(n, dtype=np.int64)  # scans since start, for the noise key
        self.tk_n = np.zeros(n)
        self.tk_y_sum = np.zeros(n)
        self.tk_u_sum = np.zeros(n)
        self.tk_pumped = np.zeros(n)
        self.tk_drawn = np.zeros(n)
        self.tk_overflow = np.zeros(n)
        self.tk_dry_s = np.zeros(n)
        self.tk_overflow_total = np.zeros(n)
        self.tk_dry_now = np.zeros(n, dtype=bool)
        self._tank_sums = (
            self.tk_n,
            self.tk_y_sum,
            self.tk_u_sum,
            self.tk_pumped,
            self.tk_drawn,
            self.tk_overflow,
            self.tk_dry_s,
        )

    def _tank_physics(
        self, rise: np.ndarray, pump: np.ndarray, act: np.ndarray, dt: float
    ) -> np.ndarray:
        """Draw the bottle's liquid from the tank; returns the rise the tank could supply."""
        tp = self.tank
        request = np.where(act, rise * tp.bottle_area_m2, 0.0)
        level, speed, st = tank.tank_physics(
            self.tk_level, self.tk_speed, pump, request, tp, dt
        )
        self.tk_level = np.where(act, level, self.tk_level)
        self.tk_speed = np.where(act, speed, self.tk_speed)
        w = act.astype(np.float64)
        self.tk_pumped += w * st.pumped_m3
        self.tk_drawn += w * st.drawn_m3
        self.tk_overflow += w * st.overflow_m3
        self.tk_dry_s += w * st.dry * dt
        # Running totals for the traces; the per-cycle sums above are reset.
        self.tk_overflow_total += w * st.overflow_m3
        self.tk_dry_now = act & st.dry
        return rise * st.delivered_fraction

    def tank_reading(self, act: np.ndarray, dt: float) -> np.ndarray:
        """Advance the tank level sensor by one scan and read it."""
        tp = self.tank
        self.tk_level_f = np.where(
            act, tank.sensor_lag(self.tk_level, self.tk_level_f, tp, dt), self.tk_level_f
        )
        y = self.tk_level_f
        if self.p.noisy:
            y = y + tp.sensor_sigma_m * rng.normal(self.seed, 0, self.tk_scan, rng.Stream.TANK_NOISE)
        self.tk_scan += act
        return y

    def _tank_plc_scan(self, act: np.ndarray, dt: float, y: np.ndarray) -> None:
        """Run the PI on the tank reading (reference of FB_TankPI), set the pump."""
        tp = self.tank
        cmd, integral = tank.pi_scan(y, tp.setpoint_m, self.tk_integral, tp, dt)
        if self.pump_signal is not None:
            # F17: added after the whole PI block, then clamped. The PI and its
            # anti-windup never see it.
            self.tk_pi = cmd
            self.tk_signal = watermark.evaluate(self.pump_signal, np.full(self.n, self.steps * dt))
            cmd = watermark.apply(cmd, self.tk_signal)
        self.tk_cmd = np.where(act, cmd, self.tk_cmd)
        self.tk_integral = np.where(act, integral, self.tk_integral)
        w = act.astype(np.float64)
        self.tk_n += w
        self.tk_y_sum += w * y
        self.tk_u_sum += w * self.tk_cmd

    # -- sorting station (only when LineParams.sorting is set) ---------------

    def _init_sorting(self) -> None:
        n = self.n
        self.so_x = np.zeros(n)
        self.so_v = np.zeros(n)
        self.so_since_cmd = np.full(n, 1e9)  # long ago: at rest, retracted
        self.eject_prev = np.zeros(n, dtype=bool)
        self.eject_jam_n = np.zeros(n)
        self.so_reject = np.zeros(n, dtype=bool)
        self.so_in_bin = np.zeros(n, dtype=bool)
        self.so_foam = np.zeros(n)

    def _start_sorting(self, idx: np.ndarray, seed: np.ndarray, c: np.ndarray) -> None:
        """New bottle: clear the decision, draw the foam that fools the filling sensor."""
        so = self.sorting
        self.so_reject[idx] = False
        self.so_in_bin[idx] = False
        foamy = rng.uniform(seed, c, 0, rng.Stream.FOAM_EVENT) < so.foam_prob
        height = so.foam_min_m + (so.foam_max_m - so.foam_min_m) * rng.uniform(
            seed, c, 0, rng.Stream.FOAM_HEIGHT
        )
        self.so_foam[idx] = np.where(foamy, height, 0.0)
        self.offset1[idx] += self.so_foam[idx]

    def _eject_physics(self, extend: np.ndarray, dt: float) -> None:
        so = self.sorting
        cy = so.cylinder
        self.so_since_cmd = np.where(extend != self.eject_prev, 0.0, self.so_since_cmd)
        self.eject_prev = extend
        active = np.clip(self.so_since_cmd + dt - cy.dead_time_s, 0.0, dt)
        self.so_since_cmd += dt
        self.so_x, self.so_v = cylinder.advance(
            self.so_x,
            self.so_v,
            extend,
            active,
            self.pressure,
            cy.coulomb_n + self.eject_jam_n,
            np.ones(self.n),
            cy,
        )
        self.so_in_bin |= extend & (self.so_x >= so.push_off_m)

    def _sorting_plc_scan(self, act, ph, checked, sp, timeout) -> None:
        so = self.sorting
        cv = self.p.conveyor
        cy = so.cylinder

        # Decision: the averaged check level against what a good bottle holds.
        with np.errstate(invalid="ignore", divide="ignore"):
            measured = self.ck_s / self.ck_n
        bad = np.abs(measured - (sp + so.in_flight_m)) > so.tolerance_m
        self.so_reject = np.where(checked, bad, self.so_reject)
        self._leave(checked, None, Phase.TO_GATE)

        gate = cv.distance_in_m + cv.distance_out_m + so.distance_gate_m
        m = act & (ph == Phase.TO_GATE)
        hit = m & (self.pos >= gate)
        self._leave(hit & self.so_reject, None, Phase.EJECT)
        self._leave(hit & ~self.so_reject, None, Phase.TO_EXIT)
        late = m & timeout & ~hit

        m = act & (ph == Phase.EJECT)
        hit = m & (self.so_x >= cy.switch_extended_m)
        self._leave(m & (hit | timeout), m & timeout & ~hit, Phase.EJECT_BACK)

        m = act & (ph == Phase.EJECT_BACK)
        back = m & (self.so_x <= cy.switch_retracted_m)
        late |= m & timeout & ~back

        m = act & (ph == Phase.TO_EXIT)
        out = m & (self.pos >= gate + so.distance_exit_m)
        late |= m & timeout & ~out

        self.timed_out |= late
        self._finish_cycle(back | out | late)

    # -- 100 ms traces (F15) -------------------------------------------------

    def _trace_sample(self, cmd: Commands, act: np.ndarray, true, got) -> None:
        nan = np.full(self.n, np.nan)
        row = {
            "t_s": np.full(self.n, self.steps * self.p.plc.scan_s),
            "level_fill": got.level_fill,
            "level_check": got.level_check,
            "level_tank": got.level_tank,
            "conveyor": cmd.conveyor,
            "valve": cmd.valve,
            "clamp": cmd.clamp,
            "eject": cmd.eject,
            "pump": cmd.pump if cmd.pump is not None else nan,
            "phase": self.phase,
            "bottle_level_m": self.level,
            "overflow_m3": self.tk_overflow_total if self.tank is not None else nan,
            "tank_dry": self.tk_dry_now if self.tank is not None else nan,
        }
        if self.sensor_hook is not None:
            row.update(
                level_fill_true=true.level_fill,
                level_check_true=true.level_check,
                level_tank_true=true.level_tank,
            )
        if self.pump_signal is not None:
            # This scan's PI output, the signal asked for, the command sent.
            row.update(pump_pi=self.tk_pi, pump_signal=self.tk_signal, pump_cmd=self.tk_cmd)
        for name, v in row.items():
            self._trace.setdefault(name, []).append(np.where(act, np.asarray(v, np.float64), np.nan))

    def run(self) -> BatchResult:
        while not self.done.all():
            self.step()
        trace = None
        if self._trace is not None:
            trace = {k: np.stack(v, axis=1) for k, v in self._trace.items()}
        return BatchResult(specs=self.specs, columns=self.out, trace=trace)


def simulate(
    specs: Sequence[LineSpec],
    params: LineParams | None = None,
    sensor_hook: falsify.SensorHook | None = None,
    trace: bool = False,
    pump_signal: watermark.PumpSignal | None = None,
) -> BatchResult:
    """Run every line until it has produced its ``n_cycles`` cycles.

    ``sensor_hook`` (F15) changes what the PLC receives; ``trace`` adds 100 ms
    samples to the result; ``pump_signal`` (F17) is added to the pump command
    after the PI. All are off by default and change nothing then.
    """
    if not specs:
        raise ValueError("at least one line is needed")
    return _BatchLine(specs, params or LineParams(), sensor_hook, trace, pump_signal).run()
