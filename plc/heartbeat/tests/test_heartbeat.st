(* Unit tests for Heartbeat, run by the STruC++ test runner (no PLC needed).
   SETUP runs before every TEST, so each test starts from a fresh block. *)

SETUP
  VAR
    hb : Heartbeat;
  END_VAR
END_SETUP

TEST 'count is 1 after the first scan'
  hb(echo_in := 16#0000);
  ASSERT_EQ(hb.count, 1, 'ECHEC compteur apres 1 scan: attendu 1');
END_TEST

TEST 'count wraps from 65535 to 0'
  VAR
    i : DINT;
  END_VAR

  (* 65535 calls bring the counter from 0 to 65535 ... *)
  FOR i := 1 TO 65535 DO
    hb(echo_in := 16#0000);
  END_FOR;
  ASSERT_EQ(hb.count, 65535, 'ECHEC compteur apres 65535 scans: attendu 65535');

  (* ... and the 65536th wraps it back to 0. *)
  hb(echo_in := 16#0000);
  ASSERT_EQ(hb.count, 0, 'ECHEC compteur apres 65536 scans: attendu 0');
END_TEST

TEST 'echo is the bitwise NOT of the input'
  (* 16#1234 = 0001 0010 0011 0100 -> NOT = 1110 1101 1100 1011 = 16#EDCB *)
  hb(echo_in := 16#1234);
  ASSERT_EQ(hb.echo_out, 16#EDCB, 'ECHEC echo(16#1234): attendu 16#EDCB');

  hb(echo_in := 16#0000);
  ASSERT_EQ(hb.echo_out, 16#FFFF, 'ECHEC echo(16#0000): attendu 16#FFFF');

  hb(echo_in := 16#FFFF);
  ASSERT_EQ(hb.echo_out, 16#0000, 'ECHEC echo(16#FFFF): attendu 16#0000');
END_TEST
