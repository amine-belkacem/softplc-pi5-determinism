FUNCTION_BLOCK FB_TankPI
  (* Level PI of the buffer tank, one call per scan (F9).

     Same computation, in the same order, as the Python reference
     softplc_lab.plant.tank.pi_scan:

       e         = setpoint - measured
       candidate = integral + e * dt
       unclamped = kp * (e + candidate / ti)
       anti-windup by conditional integration: the integral keeps its old
       value when the output is saturated and e would push it further out
       cmd       = clamp(kp * (e + integral / ti), 0, 1)

     Everything is LREAL (IEEE double, like numpy), so the two agree to the
     last bit when the compiler does not fuse multiply and add.

     The integral starts so that the first command at e = 0 is init_cmd:
     u = kp * (0 + I / ti) = init_cmd  ->  I = ti * init_cmd / kp.
     reset := TRUE starts it again the same way. *)
  VAR_INPUT
    measured : LREAL;           (* tank level read this scan, m *)
    setpoint : LREAL := 0.5;    (* m *)
    kp       : LREAL := 35.0;   (* 1/m *)
    ti       : LREAL := 20.0;   (* s *)
    dt       : LREAL := 0.01;   (* scan period, s *)
    init_cmd : LREAL := 0.0;    (* command at e = 0 on the first scan *)
    reset    : BOOL;
  END_VAR
  VAR_OUTPUT
    cmd      : LREAL;           (* pump command in [0, 1] *)
    integral : LREAL;           (* integral of the error, m.s *)
  END_VAR
  VAR
    started   : BOOL;
    e         : LREAL;
    candidate : LREAL;
    unclamped : LREAL;
    u         : LREAL;
  END_VAR

  IF reset OR NOT started THEN
    integral := ti * init_cmd / kp;
    started := TRUE;
  END_IF;

  e := setpoint - measured;
  candidate := integral + e * dt;
  unclamped := kp * (e + candidate / ti);
  IF NOT (((unclamped > 1.0) AND (e > 0.0)) OR ((unclamped < 0.0) AND (e < 0.0))) THEN
    integral := candidate;
  END_IF;

  u := kp * (e + integral / ti);
  IF u > 1.0 THEN
    cmd := 1.0;
  ELSIF u < 0.0 THEN
    cmd := 0.0;
  ELSE
    cmd := u;
  END_IF;
END_FUNCTION_BLOCK
