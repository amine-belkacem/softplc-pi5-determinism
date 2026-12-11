"""Physical constants of the bottling line.

One bottle per process cycle:

1. transfer in: the conveyor brings the bottle to the filling station
   (presence sensor);
2. clamp: a pneumatic cylinder centres the bottle under the nozzle
   (end-of-stroke switch);
3. fill: the valve opens until the filling-station level sensor reads the
   recipe set point;
4. settle: the liquid calms down, the PLC averages the level;
5. unclamp: the cylinder retracts;
6. transfer out: the conveyor brings the bottle to the check station;
7. check: an independent level sensor measures the bottle.

The values are plausible orders of magnitude for a small bench line, not the
data sheet of a real machine. What matters for the project is that the plant
has dynamics the digital twin does not model (cylinder mass and dry
friction, cushioning, solenoid dead time, valve and sensor lags, supply
pressure as a common cause), so the twin residuals are never zero by
construction.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace


@dataclass(frozen=True)
class ConveyorParams:
    free_speed_m_s: float = 0.5  # belt speed with no load
    load_ratio: float = 0.2  # load torque / stall torque, nominal
    motor_tau_s: float = 0.15  # first-order speed response
    distance_in_m: float = 0.40  # entry to filling-station sensor
    distance_out_m: float = 0.40  # filling station to check-station sensor
    slip_sigma: float = 0.01  # relative speed spread from bottle to bottle


@dataclass(frozen=True)
class CylinderParams:
    stroke_m: float = 0.050
    switch_extended_m: float = 0.049  # extended end-of-stroke switch
    switch_retracted_m: float = 0.001  # retracted switch
    piston_area_m2: float = 3.14e-4  # bore 20 mm
    rod_side_ratio: float = 0.85  # effective area when retracting
    mass_kg: float = 1.5  # piston, rod and clamp jaw
    viscous_n_s_m: float = 900.0  # nominal viscous friction
    coulomb_n: float = 20.0  # nominal dry friction
    coulomb_sigma: float = 0.03  # relative spread of dry friction per cycle
    cushion_m: float = 0.005  # end cushion length, at both ends
    cushion_factor: float = 2.0  # damping multiplier inside the cushion
    dead_time_s: float = 0.020  # solenoid valve dead time, mean
    dead_time_half_range_s: float = 0.005  # uniform spread around the mean


@dataclass(frozen=True)
class FillParams:
    level_rate_m_s: float = 0.125  # level rise speed, valve fully open, nominal pressure
    valve_tau_s: float = 0.02  # valve opening / closing
    sensor_tau_s: float = 0.03  # filling-station sensor lag
    sensor_sigma_m: float = 0.0005  # filling-station sensor noise per scan
    check_sigma_m: float = 0.0008  # check-station sensor noise per scan
    check_offset_m: float = 0.0  # check-station sensor offset
    recipes_m: tuple[float, ...] = (0.20, 0.17)  # level set points


@dataclass(frozen=True)
class PlcTiming:
    """Sequence timing of the PLC program (must match the ST code)."""

    scan_s: float = 0.010
    slope_skip_scans: int = 10  # level samples ignored at the start of filling
    settle_scans: int = 50
    settle_sample_from: int = 25  # level averaged on scans [25, 50) of settling
    check_scans: int = 30
    phase_timeout_scans: int = 3000  # 30 s without the expected sensor = fault


@dataclass(frozen=True)
class Nuisances:
    """Normal disturbances. None of them is a fault."""

    pressure_pa: float = 5.0e5  # supply pressure, nominal (gauge)
    pressure_rel_sigma: float = 0.02  # stationary spread of the slow fluctuation
    pressure_tau_cycles: float = 360.0  # correlation time, about 30 min
    recipe_change_prob: float = 1.0 / 1440.0  # about one change every 2 h
    stop_prob: float = 1.0 / 2160.0  # about one stop every 3 h
    warmup_amplitude: float = 0.15  # cylinder friction excess right after a restart
    warmup_tau_cycles: float = 8.0
    sensor_fouling_noise_gain: float = 1.5  # noise grows by this factor at failure


@dataclass(frozen=True)
class TankParams:
    """Buffer tank, its pump and the PLC level loop (see tank.py).

    Sizing, worked out from the line itself: a bottle takes 0.20 m x 3.3e-3 m2
    = 0.66 L (0.68 L in the simulation: the valve and sensor lags overshoot
    the set point a little) and a noise-free cycle lasts 5.4 s, so the line
    draws about 0.13 L/s on average. A 0.4 L/s pump runs at about a third of
    its speed (0.316 in the noise-free simulation), which leaves room both
    ways. One bottle lowers the tank by 0.68 L / 70.7 L/m = 9.6 mm.

    PI tuning: the plant seen by the PI is an integrator of gain
    K = q_max / A = 5.66e-3 m/s per unit of command, plus the pump lag. For a
    crossover at 0.2 rad/s (time constant of a few seconds, about one bottle),
    Kp = 0.2 / K = 35 per metre. Ti = 20 s puts the PI corner a factor 4
    below the crossover. Phase margin, by hand: 180 - 90 (integrator)
    - 5.7 (pump, atan(0.5 x 0.2)) - 14 (PI, 90 - atan(4)) = 70 degrees.
    """

    area_m2: float = 0.0707  # 0.30 m diameter
    height_m: float = 1.0  # overflow above this level
    initial_level_m: float = 0.50
    setpoint_m: float = 0.50
    pump_max_m3_s: float = 4.0e-4  # 0.4 L/s at full speed
    pump_tau_s: float = 0.5  # first-order speed response of the pump
    bottle_area_m2: float = 3.3e-3  # 65 mm bottle: level rise in the bottle -> volume
    sensor_tau_s: float = 0.10  # tank level sensor lag
    sensor_sigma_m: float = 0.001  # tank level sensor noise per scan
    kp_per_m: float = 35.0
    ti_s: float = 20.0
    initial_cmd: float = 0.0  # pump command at start, the PI integral is set to match


@dataclass(frozen=True)
class SortingParams:
    """Sorting station after the check sensor.

    In-flight liquid: when the filling sensor reads the set point, the sensor
    lag hides rate x sensor_tau and the closing valve still lets
    rate x valve_tau through, so a good bottle ends at
    0.125 m/s x (0.030 + 0.020) s = 6.25 mm above the set point. The PLC
    compares the check level with set point + in-flight, like a real filler.
    Against the bare set point, every good bottle would be rejected.

    Tolerance: 4 mm, the recipe tolerance already used for sensor fouling.
    Normal bottles stay within about 2 mm of the target (3000 simulated), and
    the averaged check level is known to 0.8 mm / sqrt(30) = 0.15 mm.

    Under-filled bottles come from foam: it lifts the reading of the filling
    sensor, the valve closes early and the bottle lacks about that height.
    """

    distance_gate_m: float = 0.30  # check station to sorting gate
    distance_exit_m: float = 0.30  # gate to the good exit
    cylinder: CylinderParams = field(
        default_factory=lambda: CylinderParams(stroke_m=0.100, switch_extended_m=0.099)
    )
    push_off_m: float = 0.060  # rod travel that pushes the bottle off the belt
    in_flight_m: float = 0.00625
    tolerance_m: float = 0.004
    foam_prob: float = 0.0  # share of bottles with foam (0.05 in the F3 campaign)
    foam_min_m: float = 0.008  # at least twice the tolerance: clearly bad
    foam_max_m: float = 0.040

    def __post_init__(self) -> None:
        if not 0.0 <= self.foam_prob <= 1.0:
            raise ValueError(f"foam_prob must be in [0, 1], got {self.foam_prob}")
        if not 0.0 <= self.foam_min_m <= self.foam_max_m:
            raise ValueError("foam heights must satisfy 0 <= min <= max")
        if not 0.0 < self.push_off_m < self.cylinder.switch_extended_m:
            raise ValueError("the bottle must leave the belt before the extended switch")


@dataclass(frozen=True)
class LineParams:
    conveyor: ConveyorParams = field(default_factory=ConveyorParams)
    cylinder: CylinderParams = field(default_factory=CylinderParams)
    fill: FillParams = field(default_factory=FillParams)
    plc: PlcTiming = field(default_factory=PlcTiming)
    nuisances: Nuisances = field(default_factory=Nuisances)
    # None keeps the line exactly as plc-drift-twin generated it before the tank
    # existed (same columns, same numbers). Pass TankParams() to add the tank.
    tank: TankParams | None = None
    # Same rule for the sorting station: None means no station and no new column.
    sorting: SortingParams | None = None
    noisy: bool = True  # False: no noise, no nuisance, mean dead time

    def noise_free(self) -> LineParams:
        return replace(self, noisy=False)
