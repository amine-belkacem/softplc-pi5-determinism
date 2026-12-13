FUNCTION_BLOCK FB_ProductionLine
  (* The production Grafcet of the bottling line, one call per 10 ms scan
     (J2), with its named alarms and watchdogs (J3).

     Inputs and outputs are the raw Modbus values of docs/IO_MAP.md, so this
     block is the whole PLC program except the located variables and the life
     counter (ProductionMain). It does what the Python reference
     softplc_lab.sequence.ReferenceSequence does, scan by scan, and is tested
     against it on recorded runs.

     Modes (simplified GEMMA):
       0 STOPPED   initial state; start (rising edge, stop not pressed) runs
       1 RUNNING   automatic cycle; the stop button asks for a stop
       2 STOPPING  finishes the bottle on the line, then STOPPED
       3 FAULT     at least one alarm of bits 0-12 in ALARMS; everything off
                   but the fault lamp. With none left the line is STOPPED
                   and waits for a start edge.

     Alarm states follow ISA-18.2 (J4): an alarm is active while its cause
     lasts (an event alarm, bits 3-9 and 11, until acknowledged) and
     unacknowledged from each new occurrence until acknowledged (button or
     SCADA). ALARMS = alarms_active OR alarms_unacked, so an acknowledged
     alarm returns to normal by itself when its cause goes.

     Alarm bits (ALARMS register, append only):
        0 ESTOP          emergency stop pressed
        1 MOTOR_TRIP     conveyor thermal relay open
        2 COMM_LOSS      SIM_ALIVE standing still for comm_scans scans
        3 TRANSFER_IN    S2 not seen within transfer_in_scans
        4 CLAMP_JAM      clamp end switch not reached within clamp_scans
        5 FILL_TIMEOUT   set point not reached within fill_scans
        6 TRANSFER_OUT   S3 not seen within transfer_out_scans
        7 TO_GATE        S4 not seen within to_gate_scans
        8 EJECT_JAM      reject cylinder end switch not reached within eject_scans
        9 TO_EXIT        S5 not seen within to_exit_scans
       10 EXIT_JAM       S5 occupied for exit_jam_scans
       11 VALVE_LEAK     level rising by more than leak_m in SETTLE, valve closed
       12 SENSOR_STUCK   both end switches of a cylinder at once, or a presence
                         sensor on in a step where no bottle can be there,
                         for sensor_scans
       13 TANK_HIGH      tank level above tank_high_m (warning, line runs on)
       14 TANK_LOW       tank level below tank_low_m (warning, line runs on)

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
    sim_alive_raw   : UINT;             (* %IW3, +1 per simulator step *)
    setpoint : LREAL := 0.2;            (* fill set point of the recipe, m *)
    in_flight_m : LREAL := 0.00625;     (* liquid still falling when the valve closes *)
    tolerance_m : LREAL := 0.004;
    tank_setpoint : LREAL := 0.5;
    settle_scans : DINT := 50;
    settle_sample_from : DINT := 25;
    check_scans : DINT := 30;
    scan_s : LREAL := 0.01;
    (* alarm delays in scans: about 2 to 3 times the longest normal step *)
    transfer_in_scans : DINT := 300;
    clamp_scans : DINT := 150;
    fill_scans : DINT := 400;
    transfer_out_scans : DINT := 300;
    to_gate_scans : DINT := 200;
    eject_scans : DINT := 200;
    to_exit_scans : DINT := 200;
    exit_jam_scans : DINT := 150;
    comm_scans : DINT := 10;            (* 100 ms, amendment A9 *)
    sensor_scans : DINT := 10;
    leak_m : LREAL := 0.0015;
    leak_window : DINT := 5;
    tank_high_m : LREAL := 0.80;
    tank_low_m : LREAL := 0.20;
  END_VAR
  VAR_OUTPUT
    conveyor_run, fill_valve, clamp_extend, eject_extend : BOOL;
    lamp_run, lamp_fault : BOOL;
    pump_raw : UINT;                    (* %QW1, 1 count = 1E-4 *)
    alarms : WORD;                      (* %QW2, active OR unacknowledged *)
    alarms_active : WORD;               (* ISA-18.2: cause present (events until ack) *)
    alarms_unacked : WORD;              (* ISA-18.2: not yet acknowledged *)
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
    present : WORD;                     (* alarm conditions on this scan *)
    alive_init : BOOL;
    alive_before : UINT;
    alive_still : DINT;
    s5_on : DINT;
    s2_wrong, s3_wrong, s4_wrong : DINT;
    leak_first, leak_last : LREAL;
    watch_scans : DINT;
    watch_bit : WORD;
    events : WORD;                      (* event alarms, active until acknowledged *)
    present_before : WORD;
  END_VAR

  level_fill := INT_TO_LREAL(level_fill_raw) * 1.0E-5;
  level_check := INT_TO_LREAL(level_check_raw) * 1.0E-5;
  level_tank := UINT_TO_LREAL(level_tank_raw) * 1.0E-4;

  start_pressed := pb_start AND NOT start_before;
  start_before := pb_start;

  (* -- alarm conditions on this scan (before the sequence runs) --------- *)
  present := 16#0000;
  IF NOT estop_ok THEN
    present := present OR 16#0001;
  END_IF;
  IF NOT motor_ok THEN
    present := present OR 16#0002;
  END_IF;
  IF alive_init AND (sim_alive_raw = alive_before) THEN
    alive_still := alive_still + 1;
  ELSE
    alive_before := sim_alive_raw;
    alive_init := TRUE;
    alive_still := 0;
  END_IF;
  IF alive_still >= comm_scans THEN
    present := present OR 16#0004;
  END_IF;
  IF s5_good THEN
    s5_on := s5_on + 1;
  ELSE
    s5_on := 0;
  END_IF;
  IF s5_on >= exit_jam_scans THEN
    present := present OR 16#0400;
  END_IF;
  IF level_tank > tank_high_m THEN
    present := present OR 16#2000;
  END_IF;
  IF level_tank < tank_low_m THEN
    present := present OR 16#4000;
  END_IF;
  IF (clamp_extended AND clamp_retracted) OR (eject_extended AND eject_retracted) THEN
    present := present OR 16#1000;
  END_IF;
  (* a presence sensor on in a step where the only bottle cannot be there *)
  IF s2_fill AND (phase >= 6) THEN
    s2_wrong := s2_wrong + 1;
  ELSE
    s2_wrong := 0;
  END_IF;
  IF s3_check AND ((phase <= 4) OR (phase >= 8)) THEN
    s3_wrong := s3_wrong + 1;
  ELSE
    s3_wrong := 0;
  END_IF;
  IF s4_gate AND (phase <= 6) THEN
    s4_wrong := s4_wrong + 1;
  ELSE
    s4_wrong := 0;
  END_IF;
  IF (s2_wrong >= sensor_scans) OR (s3_wrong >= sensor_scans) OR (s4_wrong >= sensor_scans) THEN
    present := present OR 16#1000;
  END_IF;

  (* -- modes ---------------------------------------------------------- *)
  (* each new occurrence is unacknowledged *)
  alarms_unacked := alarms_unacked OR (present AND NOT present_before);
  present_before := present;
  IF pb_ack THEN
    alarms_unacked := 16#0000;
    events := 16#0000;
  END_IF;
  alarms := present OR events OR alarms_unacked;
  resume := FALSE;
  IF (alarms AND 16#1FFF) <> 16#0000 THEN
    mode := 3;
  ELSIF mode = 3 THEN
    mode := 0;
  ELSIF mode = 0 THEN
    IF start_pressed AND pb_stop_ok THEN
      (* a clean start leaves nothing to resume *)
      IF NOT (phase = 0 AND scans = 0) THEN
        resume := TRUE;
        IF phase = 1 OR phase = 2 OR phase = 3 THEN
          phase := 1;
        END_IF;
        scans := 0;
        leak_first := 0.0;
        leak_last := 0.0;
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
       dt := scan_s, settle_sample_from := settle_sample_from);

    IF step_phase = 3 THEN
      (* valve closed, bottle clamped: the level must stay flat *)
      IF (scans > settle_sample_from) AND (scans <= settle_sample_from + leak_window) THEN
        leak_first := leak_first + level_fill;
      END_IF;
      IF scans > settle_scans - leak_window THEN
        leak_last := leak_last + level_fill;
      END_IF;
      IF done THEN
        IF (leak_last - leak_first) / DINT_TO_LREAL(leak_window) > leak_m THEN
          events := events OR 16#0800;
          alarms_unacked := alarms_unacked OR 16#0800;
          mode := 3;
        END_IF;
        leak_first := 0.0;
        leak_last := 0.0;
      END_IF;
    END_IF;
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
    ELSE
      (* watchdog of the step that waits for a sensor or a switch *)
      watch_scans := 0;
      watch_bit := 16#0000;
      CASE step_phase OF
        0: watch_scans := transfer_in_scans;  watch_bit := 16#0008;
        1, 4: watch_scans := clamp_scans;     watch_bit := 16#0010;
        2: watch_scans := fill_scans;         watch_bit := 16#0020;
        5: watch_scans := transfer_out_scans; watch_bit := 16#0040;
        7: watch_scans := to_gate_scans;      watch_bit := 16#0080;
        8, 9: watch_scans := eject_scans;     watch_bit := 16#0100;
        10: watch_scans := to_exit_scans;     watch_bit := 16#0200;
      END_CASE;
      IF (watch_bit <> 16#0000) AND (scans >= watch_scans) THEN
        events := events OR watch_bit;
        alarms_unacked := alarms_unacked OR watch_bit;
        mode := 3;
      END_IF;
    END_IF;
  END_IF;

  alarms_active := present OR events;
  alarms := alarms_active OR alarms_unacked;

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
