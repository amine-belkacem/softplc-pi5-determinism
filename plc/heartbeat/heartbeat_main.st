(* J0 program: maps the Heartbeat block onto the Modbus slave image.

   %QW0 -> holding register 0     heartbeat counter
   %QW1 -> holding register 1     echo output
   %MW0 -> holding register 1024  echo input (written by the PC probe) *)
PROGRAM HeartbeatMain
  VAR
    hb_count AT %QW0 : UINT;
    echo_out AT %QW1 : WORD;
    echo_in  AT %MW0 : WORD;
    hb : Heartbeat;
  END_VAR

  hb(echo_in := echo_in);
  hb_count := hb.count;
  echo_out := hb.echo_out;
END_PROGRAM

(* 10 ms is the cycle the whole project is measured at. *)
CONFIGURATION Config0
  RESOURCE Res0 ON PLC
    TASK MainTask(INTERVAL := T#10ms, PRIORITY := 0);
    PROGRAM Inst0 WITH MainTask : HeartbeatMain;
  END_RESOURCE
END_CONFIGURATION
