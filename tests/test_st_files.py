"""Static checks on the ST test files.

STruC++ 1.0.0 (the version OpenPLC Editor 4.4.1 ships) silently ignores an
ASSERT_* nested inside FOR, WHILE, REPEAT, IF or CASE: the test passes even when
that assertion is false (checked on a minimal program, 2026-12-12). An ST test
written that way would check nothing, so every assertion must sit at the top
level of its TEST, which the runner indents by exactly two spaces here.
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ST_TESTS = sorted(ROOT.glob("plc/**/tests/*.st"))
ASSERT = re.compile(r"^(\s*)ASSERT_[A-Z]+\s*\(")
OPEN = re.compile(r"^\s*(FOR|WHILE|REPEAT|IF|CASE)\b", re.IGNORECASE)
CLOSE = re.compile(r"^\s*(END_FOR|END_WHILE|END_REPEAT|END_IF|END_CASE)\b", re.IGNORECASE)


def nested_asserts(text: str) -> list[int]:
    """Line numbers of assertions inside a control block."""
    # Comments may span lines: blank them out, keeping the line numbers.
    text = re.sub(r"\(\*.*?\*\)", lambda m: "\n" * m.group().count("\n"), text, flags=re.S)
    depth, bad = 0, []
    for no, code in enumerate(text.splitlines(), 1):
        if OPEN.match(code) and re.search(r"\bEND_(IF|FOR|WHILE|CASE)\b", code):
            continue  # IF ... END_IF; on one line opens and closes
        if ASSERT.match(code) and depth > 0:
            bad.append(no)
        if OPEN.match(code):
            depth += 1
        if CLOSE.match(code) or re.match(r"^\s*UNTIL\b", code, re.IGNORECASE):
            depth -= 1
    return bad


def test_there_are_st_test_files():
    assert len(ST_TESTS) >= 3, f"ECHEC fichiers de test ST trouves: {ST_TESTS}"


def test_no_assert_inside_a_control_block():
    found = {str(p.relative_to(ROOT)): nested_asserts(p.read_text(encoding="utf-8")) for p in ST_TESTS}
    bad = {k: v for k, v in found.items() if v}
    assert not bad, f"ECHEC assertions ignorees par STruC++ (dans FOR/IF...): {bad}"


def test_the_checker_sees_a_nested_assert():
    # The checker itself must catch the case it exists for.
    sample = "TEST 'x'\n  FOR k := 1 TO 3 DO\n    ASSERT_EQ(k, 0, 'm');\n  END_FOR;\nEND_TEST\n"
    assert nested_asserts(sample) == [3], "ECHEC le controle ne voit pas l'assertion dans FOR"
    flat = "(* If this\n   passes *)\nTEST 'x'\n  IF a THEN b := 1; END_IF;\n  ASSERT_EQ(b, 1, 'm');\nEND_TEST\n"
    assert nested_asserts(flat) == [], "ECHEC faux positif (IF sur une ligne ou dans un commentaire)"
