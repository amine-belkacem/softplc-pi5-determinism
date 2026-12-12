FUNCTION_BLOCK FB_CycleFeatures
  (* Per-bottle features measured by the PLC, one call per scan while the line
     runs (F10). The Grafcet decides the phases and the transitions; this block
     only measures, so the same numbers come out whatever program drives it.

     Same computation, in the same order, as the Python reference
     softplc_lab.sequence.ReferenceSequence (_level_loop, _sequence, _finish):

       f1  transfer time: scans of TRANSFER_IN * dt when the phase ends
       f2  clamp stroke time: scans of CLAMP * dt
       f3  fill time: scans of FILL * dt when the level reaches the set point
       f4  least-squares slope of the fill level against t, on the fill scans
           after the first slope_skip_scans; valid only with 5 points or more
       f5  settled level (mean of SETTLE scans after settle_sample_from)
           minus the check-station level (mean of the CHECK scans)
       f6  standard deviation (n - 1) of the settled level
       t1  mean tank level over the bottle, t2  mean pump command

     Phase numbers are those of softplc_lab.plant.line.Phase:
       0 TRANSFER_IN, 1 CLAMP, 2 FILL, 3 SETTLE, 4 UNCLAMP, 5 TRANSFER_OUT,
       6 CHECK, 7 TO_GATE, 8 EJECT, 9 EJECT_BACK, 10 TO_EXIT.

     Order inside one call, as in one Python scan: resume, tank sums, the
     phase's own measurement, then the end of the bottle.

     The outputs keep the last finished bottle; ready is TRUE on the call where
     it finished. A stop in the middle (resume) marks the bottle interrupted:
     its durations mean nothing, as in the reference. *)
  VAR_INPUT
    phase       : INT;            (* phase active during this scan *)
    done        : BOOL;           (* this phase ends on this scan *)
    finish      : BOOL;           (* the bottle leaves the line on this scan *)
    resume      : BOOL;           (* restart after a stop in the middle of a bottle *)
    level_fill  : LREAL;          (* m, filling-station level *)
    level_check : LREAL;          (* m, check-station level *)
    level_tank  : LREAL;          (* m, buffer tank level *)
    pump        : LREAL;          (* pump command sent on this scan, 0..1 *)
    setpoint    : LREAL;          (* m, fill set point of the recipe *)
    dt          : LREAL := 0.01;  (* scan period, s *)
    slope_skip_scans   : DINT := 10;
    settle_sample_from : DINT := 25;
  END_VAR
  VAR_OUTPUT
    f1_transfer_s   : LREAL;
    f2_stroke_s     : LREAL;
    f3_fill_s       : LREAL;
    f4_slope_m_s    : LREAL;
    f5_sensor_gap_m : LREAL;
    f6_level_std_m  : LREAL;
    t1_tank_level_m : LREAL;
    t2_pump_cmd     : LREAL;
    check_level_m   : LREAL;      (* mean CHECK level of the last finished bottle *)
    bottle_check_m  : LREAL;      (* mean CHECK level of the bottle in progress, set
                                     on the call where CHECK ends: the sort decision *)
    f4_valid        : BOOL;       (* FALSE: fewer than 5 fill points *)
    settle_valid    : BOOL;       (* FALSE: fewer than 2 settle points, f5 f6 unknown *)
    interrupted     : BOOL;
    ready           : BOOL;       (* a bottle finished on this call *)
    bottles         : DINT;       (* bottles finished since start *)
  END_VAR
  VAR
    scans : DINT;                 (* scans in the current phase, this one included *)
    t     : LREAL;
    d     : LREAL;
    mean  : LREAL;
    (* least-squares sums of the fill: n, sum t, sum y, sum t2, sum t y *)
    fit_n  : LREAL;
    fit_t  : LREAL;
    fit_y  : LREAL;
    fit_tt : LREAL;
    fit_ty : LREAL;
    (* settled level, relative to the set point: n, sum d, sum d2 *)
    st_n  : LREAL;
    st_s  : LREAL;
    st_ss : LREAL;
    ck_n  : LREAL;
    ck_s  : LREAL;
    tk_n  : DINT;
    tk_y  : LREAL;
    tk_u  : LREAL;
    (* values of the bottle in progress *)
    cur_f1    : LREAL;
    cur_f2    : LREAL;
    cur_f3    : LREAL;
    cur_f4    : LREAL;
    cur_f4_ok : BOOL;
    cur_check : LREAL;
    cur_interrupted : BOOL;
  END_VAR

  ready := FALSE;

  IF resume THEN
    (* the clamp let go: the settle and check statistics start again *)
    cur_interrupted := TRUE;
    st_n := 0.0;
    st_s := 0.0;
    st_ss := 0.0;
    ck_n := 0.0;
    ck_s := 0.0;
    scans := 0;
  END_IF;

  tk_n := tk_n + 1;
  tk_y := tk_y + level_tank;
  tk_u := tk_u + pump;

  scans := scans + 1;
  t := DINT_TO_LREAL(scans) * dt;

  CASE phase OF
    0: (* TRANSFER_IN *)
      IF done THEN
        cur_f1 := t;
      END_IF;
    1: (* CLAMP *)
      IF done THEN
        cur_f2 := t;
      END_IF;
    2: (* FILL *)
      IF scans > slope_skip_scans THEN
        fit_n := fit_n + 1.0;
        fit_t := fit_t + t;
        fit_y := fit_y + level_fill;
        fit_tt := fit_tt + t * t;
        fit_ty := fit_ty + t * level_fill;
      END_IF;
      IF done THEN
        cur_f3 := t;
        IF fit_n >= 5.0 THEN
          cur_f4 := (fit_n * fit_ty - fit_t * fit_y) / (fit_n * fit_tt - fit_t * fit_t);
          cur_f4_ok := TRUE;
        END_IF;
      END_IF;
    3: (* SETTLE *)
      IF scans > settle_sample_from THEN
        d := level_fill - setpoint;
        st_n := st_n + 1.0;
        st_s := st_s + d;
        st_ss := st_ss + d * d;
      END_IF;
    6: (* CHECK *)
      ck_n := ck_n + 1.0;
      ck_s := ck_s + level_check;
      IF done THEN
        cur_check := ck_s / ck_n;
        bottle_check_m := cur_check;
      END_IF;
  END_CASE;

  IF done THEN
    scans := 0;
  END_IF;

  IF finish THEN
    f1_transfer_s := cur_f1;
    f2_stroke_s := cur_f2;
    f3_fill_s := cur_f3;
    f4_slope_m_s := cur_f4;
    f4_valid := cur_f4_ok;
    settle_valid := st_n >= 2.0;
    IF settle_valid THEN
      mean := st_s / st_n;
      f5_sensor_gap_m := (mean + setpoint) - cur_check;
      f6_level_std_m := SQRT(MAX((st_ss - st_n * (mean * mean)) / (st_n - 1.0), 0.0));
    ELSE
      f5_sensor_gap_m := 0.0;
      f6_level_std_m := 0.0;
    END_IF;
    t1_tank_level_m := tk_y / DINT_TO_LREAL(tk_n);
    t2_pump_cmd := tk_u / DINT_TO_LREAL(tk_n);
    check_level_m := cur_check;
    interrupted := cur_interrupted;
    ready := TRUE;
    bottles := bottles + 1;
    (* new bottle *)
    fit_n := 0.0;
    fit_t := 0.0;
    fit_y := 0.0;
    fit_tt := 0.0;
    fit_ty := 0.0;
    st_n := 0.0;
    st_s := 0.0;
    st_ss := 0.0;
    ck_n := 0.0;
    ck_s := 0.0;
    tk_n := 0;
    tk_y := 0.0;
    tk_u := 0.0;
    cur_f1 := 0.0;
    cur_f2 := 0.0;
    cur_f3 := 0.0;
    cur_f4 := 0.0;
    cur_f4_ok := FALSE;
    cur_check := 0.0;
    cur_interrupted := FALSE;
  END_IF;
END_FUNCTION_BLOCK
