(* Self-check of the test chain: this expectation is deliberately wrong
   (NOT 16#1234 is 16#EDCB, not 16#EDCC). CI runs it and requires it to FAIL.
   If it ever passes, the ST test runner is not really checking anything. *)

SETUP
  VAR
    hb : Heartbeat;
  END_VAR
END_SETUP

TEST 'deliberately wrong expectation'
  hb(echo_in := 16#1234);
  ASSERT_EQ(hb.echo_out, 16#EDCC, 'attendu volontairement faux');
END_TEST
