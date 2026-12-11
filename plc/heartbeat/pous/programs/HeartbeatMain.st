PROGRAM HeartbeatMain
  (* J0 program: maps the Heartbeat block onto the Modbus slave image.

     %QW0 -> holding register 0     heartbeat counter
     %QW1 -> holding register 1     echo output
     %MW0 -> holding register 1024  echo input (written by the PC probe) *)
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
