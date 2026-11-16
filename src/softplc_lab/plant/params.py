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
class LineParams:
    conveyor: ConveyorParams = field(default_factory=ConveyorParams)
    cylinder: CylinderParams = field(default_factory=CylinderParams)
    fill: FillParams = field(default_factory=FillParams)
    plc: PlcTiming = field(default_factory=PlcTiming)
    nuisances: Nuisances = field(default_factory=Nuisances)
    noisy: bool = True  # False: no noise, no nuisance, mean dead time

    def noise_free(self) -> LineParams:
        return replace(self, noisy=False)
