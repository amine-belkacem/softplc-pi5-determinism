PROGRAM ProductionMain
  (* J2 PLC program: FB_ProductionLine on the register map of docs/IO_MAP.md.
     The simulator is the Modbus server (remote I/O); OpenPLC polls it with
     its Modbus master plugin, which fills these located variables.

     PLC_ALIVE (%QW0) counts the scans so the simulator can tell a running PLC
     from a frozen one; SIM_ALIVE (%IW3) is watched for the same purpose in
     the other direction (COMM_LOSS alarm, J3). ALARMS (%QW2) carries the
     alarm bits listed in FB_ProductionLine (active OR unacknowledged).

     For the SCADA (OPC UA, J4): scada_ack acknowledges like the button (the
     program clears it after use), tank_setpoint_m moves the tank level set
     point (kept within 0.10-0.90 m), alarms_active and alarms_unacked give
     the ISA-18.2 state of every alarm.

     IN_FLIGHT_M is the liquid still falling when the valve closes, as measured
     on the bench, not the 6.25 mm of the plant alone: the Modbus round trip
     closes the valve later. 11.1 mm was measured over Wi-Fi on 2026-12-12
     (docs/PROCESS.md, results/j2); it is measured again on the Ethernet
     link before the F3 campaign. *)
  VAR
    s1_entry        AT %IX0.0 : BOOL;
    s2_fill         AT %IX0.1 : BOOL;
    s3_check        AT %IX0.2 : BOOL;
    s4_gate         AT %IX0.3 : BOOL;
    s5_good         AT %IX0.4 : BOOL;
    s6_reject       AT %IX0.5 : BOOL;
    clamp_extended  AT %IX0.6 : BOOL;
    clamp_retracted AT %IX0.7 : BOOL;
    eject_extended  AT %IX1.0 : BOOL;
    eject_retracted AT %IX1.1 : BOOL;
    motor_ok        AT %IX1.2 : BOOL;
    estop_ok        AT %IX1.3 : BOOL;
    pb_start        AT %IX1.4 : BOOL;
    pb_stop_ok      AT %IX1.5 : BOOL;
    pb_ack          AT %IX1.6 : BOOL;
    level_fill      AT %IW0 : INT;
    level_check     AT %IW1 : INT;
    level_tank      AT %IW2 : UINT;
    sim_alive       AT %IW3 : UINT;

    conveyor_run    AT %QX0.0 : BOOL;
    fill_valve      AT %QX0.1 : BOOL;
    clamp_extend    AT %QX0.2 : BOOL;
    eject_extend    AT %QX0.3 : BOOL;
    lamp_run        AT %QX0.4 : BOOL;
    lamp_fault      AT %QX0.5 : BOOL;
    plc_alive       AT %QW0 : UINT;
    pump_speed      AT %QW1 : UINT;
    alarms          AT %QW2 : WORD;

    line : FB_ProductionLine;
    scada_ack : BOOL;                 (* written by the SCADA, one scan *)
    tank_setpoint_m : LREAL := 0.5;   (* written by the SCADA *)
    tank_sp : LREAL;
    alarms_active : WORD;
    alarms_unacked : WORD;
  END_VAR
  VAR CONSTANT
    IN_FLIGHT_M : LREAL := 0.0111;  (* Wi-Fi bench, 2026-12-12 *)
  END_VAR

  tank_sp := LIMIT(0.10, tank_setpoint_m, 0.90);
  line(s1_entry := s1_entry, s2_fill := s2_fill, s3_check := s3_check,
       s4_gate := s4_gate, s5_good := s5_good, s6_reject := s6_reject,
       clamp_extended := clamp_extended, clamp_retracted := clamp_retracted,
       eject_extended := eject_extended, eject_retracted := eject_retracted,
       motor_ok := motor_ok, estop_ok := estop_ok,
       pb_start := pb_start, pb_stop_ok := pb_stop_ok, pb_ack := pb_ack OR scada_ack,
       level_fill_raw := level_fill, level_check_raw := level_check,
       level_tank_raw := level_tank, sim_alive_raw := sim_alive,
       in_flight_m := IN_FLIGHT_M, tank_setpoint := tank_sp);
  scada_ack := FALSE;

  conveyor_run := line.conveyor_run;
  fill_valve := line.fill_valve;
  clamp_extend := line.clamp_extend;
  eject_extend := line.eject_extend;
  lamp_run := line.lamp_run;
  lamp_fault := line.lamp_fault;
  pump_speed := line.pump_raw;
  alarms := line.alarms;
  alarms_active := line.alarms_active;
  alarms_unacked := line.alarms_unacked;
  plc_alive := plc_alive + 1;   (* UINT wraps 65535 -> 0 *)
END_PROGRAM
