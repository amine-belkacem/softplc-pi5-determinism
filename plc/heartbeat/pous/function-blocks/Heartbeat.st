FUNCTION_BLOCK Heartbeat
  (* Bring-up function block for J0.

     count    : +1 per scan, wraps 65535 -> 0. Read over Modbus, it proves the
                task is scanning and gives a rough scan period.
     echo_out : bitwise NOT of echo_in. A plain copy could be faked by the
                Modbus layer; NOT can only come from the program itself. *)
  VAR_INPUT
    echo_in : WORD;
  END_VAR
  VAR_OUTPUT
    count    : UINT;
    echo_out : WORD;
  END_VAR

  (* Explicit wrap: no reliance on how the target handles UINT overflow. *)
  IF count = 65535 THEN
    count := 0;
  ELSE
    count := count + 1;
  END_IF;

  echo_out := NOT echo_in;
END_FUNCTION_BLOCK
