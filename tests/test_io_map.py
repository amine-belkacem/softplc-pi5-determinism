"""The I/O map is a contract with the PLC program and two other repositories."""

from pathlib import Path

import pytest

from softplc_lab import io_map as io

# Frozen on 2026-12-11. New signals may be added below; a line already here
# must never change.
FROZEN = {
    "S1_ENTRY": "%IX0.0", "S2_FILL": "%IX0.1", "S3_CHECK": "%IX0.2", "S4_GATE": "%IX0.3",
    "S5_GOOD": "%IX0.4", "S6_REJECT": "%IX0.5", "CLAMP_EXTENDED": "%IX0.6",
    "CLAMP_RETRACTED": "%IX0.7", "EJECT_EXTENDED": "%IX1.0", "EJECT_RETRACTED": "%IX1.1",
    "MOTOR_OK": "%IX1.2", "ESTOP_OK": "%IX1.3", "PB_START": "%IX1.4", "PB_STOP_OK": "%IX1.5",
    "PB_ACK": "%IX1.6",
    "LEVEL_FILL": "%IW0", "LEVEL_CHECK": "%IW1", "LEVEL_TANK": "%IW2", "SIM_ALIVE": "%IW3",
    "CONVEYOR_RUN": "%QX0.0", "FILL_VALVE": "%QX0.1", "CLAMP_EXTEND": "%QX0.2",
    "EJECT_EXTEND": "%QX0.3", "LAMP_RUN": "%QX0.4", "LAMP_FAULT": "%QX0.5",
    "PLC_ALIVE": "%QW0", "PUMP_SPEED": "%QW1", "ALARMS": "%QW2",
}  # fmt: skip


def check(name, got, want):
    assert got == want, f"ECHEC {name}: obtenu={got!r} attendu={want!r}"


def test_addresses_are_frozen():
    check("carte d'E/S", {s.name: s.iec for s in io.SIGNALS}, FROZEN)


@pytest.mark.parametrize("table", io.Table)
def test_addresses_are_contiguous_from_zero(table):
    # One block per table: the PLC polls each table with a single request.
    got = [s.address for s in io.signals_in(table)]
    check(f"adresses {table.label}", got, list(range(len(got))))


@pytest.mark.parametrize(
    ("signal", "value", "register"),
    [
        (io.LEVEL_FILL, 0.20, 20000),  # 0.20 m / 0.00001 m
        (io.LEVEL_FILL, -0.0005, 65486),  # -50 counts -> 65536 - 50
        (io.LEVEL_FILL, 0.40, 32767),  # 40000 counts, above the INT range: saturates
        (io.LEVEL_FILL, -0.40, 32768),  # -32768 in two's complement
        (io.LEVEL_TANK, 0.50, 5000),  # 0.50 m / 0.0001 m
        (io.LEVEL_TANK, 1.2, 10000),  # tank transmitter range is 0 to 1 m
        (io.LEVEL_TANK, -0.01, 0),
        (io.PUMP_SPEED, 0.3501, 3501),  # 35.01 %
        (io.PUMP_SPEED, 1.5, 10000),
    ],
)
def test_encode(signal, value, register):
    check(f"{signal.name}({value})", signal.encode(value), register)


def test_decode_signed_register():
    # 65486 - 65536 = -50 counts = -0.50 mm
    assert io.LEVEL_FILL.decode(65486) == pytest.approx(-0.0005, abs=1e-12)


@pytest.mark.parametrize("signal", [io.LEVEL_FILL, io.LEVEL_CHECK, io.LEVEL_TANK, io.PUMP_SPEED])
def test_round_trip_error_is_half_a_count(signal):
    for value in (0.0, 0.1234567, 0.2, 0.3):
        error = abs(signal.decode(signal.encode(value)) - value)
        assert error <= signal.per_count / 2 + 1e-12, (
            f"ECHEC {signal.name}({value}): erreur obtenue={error} maximum={signal.per_count / 2}"
        )


def test_bad_values_are_refused():
    with pytest.raises(ValueError):
        io.LEVEL_FILL.encode(float("nan"))
    with pytest.raises(ValueError):
        io.LEVEL_FILL.decode(65536)


def test_seed_ranges_do_not_overlap():
    ranges = sorted((first, last) for _, first, last in io.SEED_RANGES)
    assert all(first <= last for first, last in ranges)
    for (_, last), (following, _) in zip(ranges, ranges[1:], strict=False):
        assert last < following, f"ECHEC plages de graines: {last} et {following} se chevauchent"


def test_document_is_up_to_date():
    doc = Path(__file__).parents[1] / "docs" / "IO_MAP.md"
    assert doc.read_text(encoding="utf-8") == io.to_markdown(), (
        "ECHEC docs/IO_MAP.md: lancer python -m softplc_lab.io_map --write docs/IO_MAP.md"
    )
