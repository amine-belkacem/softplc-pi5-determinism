FUNCTION_BLOCK FB_ProductionLine
  (* The production Grafcet of the bottling line, one call per 10 ms scan (J2).

     Inputs and outputs are the raw Modbus values of docs/IO_MAP.md, so this
     block is the whole PLC program except the located variables and the life
     counter (ProductionMain). It does what the Python reference
     softplc_lab.sequence.ReferenceSequence does, scan by scan, and is tested
     against it on recorded runs.

     Modes (simplified GEMMA):
       0 STOPPED   initial state; start (rising edge, stop not pressed) runs
       1 RUNNING   automatic cycle; the stop button asks for a stop
       2 STOPPING  finishes the bottle on the line, then STOPPED
       3 FAULT     emergency stop, thermal trip or a step blocked longer than
                   phase_timeout_scans; everything off but the fault lamp;
                   acknowledge -> STOPPED once the line is healthy
     One general fault only: naming each fault in its own delay (F4) is J3.

     Bottle steps (softplc_lab.plant.line.Phase), transition to the next:
       0 TRANSFER_IN   conveyor        S2_FILL
       1 CLAMP         clamp out       CLAMP_EXTENDED
       2 FILL          clamp, valve    level >= set point
       3 SETTLE        clamp           settle_scans
       4 UNCLAMP       -               CLAMP_RETRACTED
       5 TRANSFER_OUT  conveyor        S3_CHECK
       6 CHECK         -               check_scans, then sort decision
       7 TO_GATE       conveyor        S4_GATE -> 8 if rejected, else 10
       8 EJECT         ejector out     EJECT_EXTENDED
       9 EJECT_BACK    -               EJECT_RETRACTED -> bottle out
      10 TO_EXIT       conveyor        S5_GOOD -> bottle out
     A restart after a stop in the middle of a bottle goes back to CLAMP if the
     clamp had the bottle (CLAMP, FILL, SETTLE), else to the same step. *)
  VAR_INPUT
    s1_entry, s2_fill, s3_check, s4_gate, s5_good, s6_reject : BOOL;
    clamp_extended, clamp_retracted : BOOL;
    eject_extended, eject_retracted : BOOL;
    motor_ok, estop_ok : BOOL;          (* normally closed: FALSE = fault *)
    pb_start, pb_stop_ok, pb_ack : BOOL;
    level_fill_raw  : INT;              (* %IW0, 1 count = 1E-5 m *)
    level_check_raw : INT;              (* %IW1, 1 count = 1E-5 m *)
    level_tank_raw  : UINT;             (* %IW2, 1 count = 1E-4 m *)
    setpoint : LREAL := 0.2;            (* fill set point of the recipe, m *)
    in_flight_m : LREAL := 0.00625;     (* liquid still falling when the valve closes *)
    tolerance_m : LREAL := 0.004;
    tank_setpoint : LREAL := 0.5;
    settle_scans : DINT := 50;
    check_scans : DINT := 30;
    phase_timeout_scans : DINT := 3000;
    scan_s : LREAL := 0.01;
  END_VAR
  VAR_OUTPUT
    conveyor_run, fill_valve, clamp_extend, eject_extend : BOOL;
    lamp_run, lamp_fault : BOOL;
    pump_raw : UINT;                    (* %QW1, 1 count = 1E-4 *)
    pump_speed : LREAL;                 (* the same command before encoding *)
    mode : INT;
    phase : INT;
    good : DINT;                        (* bottles sent to the good exit *)
    rejected : DINT;                    (* bottles sent to the reject bin *)
  END_VAR
  VAR
    pi : FB_TankPI;
    fc : FB_CycleFeatures;
    scans : DINT;                       (* scans in the current step *)
    start_before : BOOL;
    start_pressed : BOOL;
    reject : BOOL;
    level_fill, level_check, level_tank : LREAL;
    step_phase : INT;                   (* step at the start of the sequence *)
    next_phase : INT;
    done : BOOL;
    finish : BOOL;
    resume : BOOL;
    count_d : DINT;
    frac : LREAL;
  END_VAR

  level_fill := INT_TO_LREAL(level_fill_raw) * 1.0E-5;
  level_check := INT_TO_LREAL(level_check_raw) * 1.0E-5;
  level_tank := UINT_TO_LREAL(level_tank_raw) * 1.0E-4;

  (* -- modes ---------------------------------------------------------- *)
  start_pressed := pb_start AND NOT start_before;
  start_before := pb_start;
  resume := FALSE;
  IF NOT (estop_ok AND motor_ok) THEN
    mode := 3;
  ELSIF mode = 3 THEN
    IF pb_ack THEN
      mode := 0;
    END_IF;
  ELSIF mode = 0 THEN
    IF start_pressed AND pb_stop_ok THEN
      (* a clean start leaves nothing to resume *)
      IF NOT (phase = 0 AND scans = 0) THEN
        resume := TRUE;
        IF phase = 1 OR phase = 2 OR phase = 3 THEN
          phase := 1;
        END_IF;
        scans := 0;
      END_IF;
      mode := 1;
    END_IF;
  ELSIF NOT pb_stop_ok THEN
    mode := 2;
  END_IF;

  IF mode = 1 OR mode = 2 THEN
    (* -- tank level loop ---------------------------------------------- *)
    pi(measured := level_tank, setpoint := tank_setpoint, dt := scan_s);
    pump_speed := pi.cmd;

    (* -- bottle sequence ---------------------------------------------- *)
    scans := scans + 1;
    step_phase := phase;
    next_phase := phase;
    done := FALSE;
    finish := FALSE;
    CASE phase OF
      0: done := s2_fill;          next_phase := 1;
      1: done := clamp_extended;   next_phase := 2;
      2: done := level_fill >= setpoint; next_phase := 3;
      3: done := scans >= settle_scans;  next_phase := 4;
      4: done := clamp_retracted;  next_phase := 5;
      5: done := s3_check;         next_phase := 6;
      6: done := scans >= check_scans;   next_phase := 7;
      7: done := s4_gate;          next_phase := 10;
      8: done := eject_extended;   next_phase := 9;
      9: done := eject_retracted;  finish := done; next_phase := 0;
      10: done := s5_good;         finish := done; next_phase := 0;
    END_CASE;

    fc(phase := step_phase, done := done, finish := finish, resume := resume,
       level_fill := level_fill, level_check := level_check,
       level_tank := level_tank, pump := pump_speed, setpoint := setpoint,
       dt := scan_s);

    IF step_phase = 6 AND done THEN
      reject := ABS(fc.bottle_check_m - (setpoint + in_flight_m)) > tolerance_m;
    END_IF;
    IF step_phase = 7 AND reject THEN
      next_phase := 8;
    END_IF;

    IF done THEN
      phase := next_phase;
      scans := 0;
      IF finish THEN
        IF step_phase = 9 THEN
          rejected := rejected + 1;
        ELSE
          good := good + 1;
        END_IF;
        reject := FALSE;
        IF mode = 2 THEN
          mode := 0;
        END_IF;
      END_IF;
    ELSIF scans >= phase_timeout_scans THEN
      mode := 3;
    END_IF;
  END_IF;

  (* -- outputs ------------------------------------------------------------ *)
  IF mode = 1 OR mode = 2 THEN
    conveyor_run := phase = 0 OR phase = 5 OR phase = 7 OR phase = 10;
    fill_valve := phase = 2;
    clamp_extend := phase = 1 OR phase = 2 OR phase = 3;
    eject_extend := phase = 8;
    lamp_run := TRUE;
    lamp_fault := FALSE;
    (* register = round(speed / 1E-4) clamped to 0..10000, halves to even
       like Python's round: LREAL_TO_DINT rounds them away from zero *)
    count_d := LREAL_TO_DINT(pump_speed / 1.0E-4);
    frac := pump_speed / 1.0E-4 - DINT_TO_LREAL(count_d);
    IF (frac = -0.5) AND ((count_d MOD 2) <> 0) THEN
      count_d := count_d - 1;
    END_IF;
    IF count_d < 0 THEN
      count_d := 0;
    ELSIF count_d > 10000 THEN
      count_d := 10000;
    END_IF;
    pump_raw := DINT_TO_UINT(count_d);
  ELSE
    conveyor_run := FALSE;
    fill_valve := FALSE;
    clamp_extend := FALSE;
    eject_extend := FALSE;
    lamp_run := FALSE;
    lamp_fault := mode = 3;
    pump_raw := 0;
  END_IF;
END_FUNCTION_BLOCK
