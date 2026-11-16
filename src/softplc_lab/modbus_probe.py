"""Modbus TCP probe for the J0 bring-up of OpenPLC Runtime v4 on the Pi 5.

It talks to the ``Heartbeat`` test program (plc/heartbeat/heartbeat.st) through
the runtime's Modbus slave plugin and answers three questions:

1. Is the PLC program actually scanning?   -> the heartbeat counter moves.
2. Is it *our* program that answers?       -> the echo register returns NOT(x),
                                              which only the program computes.
3. Roughly how fast does it scan, and how long does a Modbus round trip take
   from this PC?  -> estimated scan period and an RTT sample.

The RTT measured here is a first look, not the M5 measurement: it includes
the Windows network stack and Python scheduling. The real figures come later
from tcpdump timestamps on the Pi.

Register map (holding registers, OpenPLC v4 Modbus slave plugin):
    HR 0      %QW0  heartbeat counter (UINT, +1 per scan, wraps 65535 -> 0)
    HR 1      %QW1  echo output = NOT(echo input)
    HR 1024   %MW0  echo input, written by this probe
"""

from __future__ import annotations

import argparse
import json
import platform
import statistics
import sys
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException

HR_HEARTBEAT = 0
HR_ECHO_OUT = 1
HR_ECHO_IN = 1024  # first %MW register in the OpenPLC Modbus map

COUNTER_MODULUS = 1 << 16  # UINT counter wraps at 65536
WORD_MASK = 0xFFFF

DEFAULT_PORT = 502
DEFAULT_TIMEOUT_S = 1.0
DEFAULT_HEARTBEAT_WINDOW_S = 5.0
DEFAULT_ECHO_TIMEOUT_S = 1.0
DEFAULT_RTT_SAMPLES = 1000
ECHO_TEST_VALUES = (0x0000, 0x1234, 0xA5A5, 0xFFFF)
# Wi-Fi is used for functional work only; latency results need the cable.
# Labelling every report makes it impossible to mix the two up later.
LINK_TYPES = ("ethernet", "wifi", "loopback", "unknown")


class ProbeError(RuntimeError):
    """Raised when the PLC does not behave as the heartbeat program should."""


@dataclass
class HeartbeatResult:
    window_s: float
    count_delta: int
    estimated_period_ms: float


@dataclass
class RttResult:
    samples: int
    min_us: float
    median_us: float
    mean_us: float
    stdev_us: float
    p99_us: float
    max_us: float


@dataclass
class ProbeReport:
    host: str
    port: int
    link: str
    started_at_utc: str
    client_platform: str
    heartbeat: HeartbeatResult
    echo_values_checked: list[int] = field(default_factory=list)
    rtt: RttResult | None = None


def counter_delta(before: int, after: int, modulus: int = COUNTER_MODULUS) -> int:
    """Number of increments between two readings of a wrapping counter.

    Only valid if the counter wrapped at most once between the readings,
    i.e. fewer than 65536 scans: about 11 minutes at a 10 ms cycle.
    """
    if not (0 <= before < modulus and 0 <= after < modulus):
        raise ValueError(f"counter values must be in [0, {modulus}): got {before}, {after}")
    return (after - before) % modulus


def expected_echo(value: int) -> int:
    """What the PLC program must return for a given echo input (bitwise NOT on 16 bits)."""
    return ~value & WORD_MASK


def percentile(sorted_values: list[float], q: float) -> float:
    """Nearest-rank percentile. Input must already be sorted; q in [0, 100]."""
    if not sorted_values:
        raise ValueError("percentile of an empty list")
    if not 0.0 <= q <= 100.0:
        raise ValueError(f"q must be in [0, 100], got {q}")
    rank = max(1, -(-len(sorted_values) * q // 100))  # ceil without floats drifting
    return sorted_values[int(rank) - 1]


def summarize_rtt(samples_us: list[float]) -> RttResult:
    if len(samples_us) < 2:
        raise ValueError("need at least 2 RTT samples for a dispersion")
    ordered = sorted(samples_us)
    return RttResult(
        samples=len(ordered),
        min_us=ordered[0],
        median_us=statistics.median(ordered),
        mean_us=statistics.fmean(ordered),
        stdev_us=statistics.stdev(ordered),
        p99_us=percentile(ordered, 99.0),
        max_us=ordered[-1],
    )


class PlcProbe:
    def __init__(self, client: ModbusTcpClient, device_id: int = 1):
        self._client = client
        self._device_id = device_id

    def read_register(self, address: int) -> int:
        try:
            response = self._client.read_holding_registers(address, count=1, device_id=self._device_id)
        except ModbusException as exc:
            raise ProbeError(f"reading HR {address} failed: {exc}") from exc
        if response.isError():
            raise ProbeError(f"reading HR {address} returned a Modbus error: {response}")
        return response.registers[0]

    def write_register(self, address: int, value: int) -> None:
        try:
            response = self._client.write_register(address, value, device_id=self._device_id)
        except ModbusException as exc:
            raise ProbeError(f"writing HR {address} failed: {exc}") from exc
        if response.isError():
            raise ProbeError(f"writing HR {address} returned a Modbus error: {response}")

    def check_heartbeat(self, window_s: float = DEFAULT_HEARTBEAT_WINDOW_S) -> HeartbeatResult:
        if window_s <= 0:
            raise ValueError("window_s must be positive")
        first = self.read_register(HR_HEARTBEAT)
        t0 = time.perf_counter()
        time.sleep(window_s)
        last = self.read_register(HR_HEARTBEAT)
        elapsed = time.perf_counter() - t0
        delta = counter_delta(first, last)
        if delta == 0:
            raise ProbeError(
                f"heartbeat did not move in {elapsed:.2f} s (stayed at {first}): "
                "is the PLC program running?"
            )
        return HeartbeatResult(
            window_s=elapsed,
            count_delta=delta,
            estimated_period_ms=1000.0 * elapsed / delta,
        )

    def check_echo(self, value: int, timeout_s: float = DEFAULT_ECHO_TIMEOUT_S) -> None:
        """Write ``value`` and wait until the program publishes NOT(value).

        The program needs at least one scan to react, so we poll instead of
        reading once.
        """
        if not 0 <= value <= WORD_MASK:
            raise ValueError(f"echo value must fit in 16 bits, got {value}")
        want = expected_echo(value)
        self.write_register(HR_ECHO_IN, value)
        deadline = time.perf_counter() + timeout_s
        got = self.read_register(HR_ECHO_OUT)
        while got != want:
            if time.perf_counter() > deadline:
                raise ProbeError(
                    f"ECHEC echo: obtenu=0x{got:04X} attendu=0x{want:04X} "
                    f"(entree 0x{value:04X}, delai {timeout_s} s depasse)"
                )
            time.sleep(0.001)
            got = self.read_register(HR_ECHO_OUT)

    def measure_rtt(self, samples: int = DEFAULT_RTT_SAMPLES) -> list[float]:
        """Round-trip time of a 1-register read, in microseconds, client side."""
        if samples < 2:
            raise ValueError("samples must be >= 2")
        rtt_us: list[float] = []
        for _ in range(samples):
            t0 = time.perf_counter_ns()
            self.read_register(HR_HEARTBEAT)
            rtt_us.append((time.perf_counter_ns() - t0) / 1000.0)
        return rtt_us


def run_probe(host: str, port: int, *, heartbeat_window_s: float, rtt_samples: int,
              link: str = "unknown", timeout_s: float = DEFAULT_TIMEOUT_S) -> ProbeReport:
    if link not in LINK_TYPES:
        raise ValueError(f"link must be one of {LINK_TYPES}, got {link!r}")
    client = ModbusTcpClient(host, port=port, timeout=timeout_s, retries=0)
    if not client.connect():
        raise ProbeError(f"cannot connect to Modbus server {host}:{port}")
    try:
        probe = PlcProbe(client)
        started = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        heartbeat = probe.check_heartbeat(heartbeat_window_s)
        for value in ECHO_TEST_VALUES:
            probe.check_echo(value)
        rtt = summarize_rtt(probe.measure_rtt(rtt_samples)) if rtt_samples else None
        return ProbeReport(
            host=host,
            port=port,
            link=link,
            started_at_utc=started,
            client_platform=f"{platform.system()} {platform.release()} / Python {platform.python_version()}",
            heartbeat=heartbeat,
            echo_values_checked=list(ECHO_TEST_VALUES),
            rtt=rtt,
        )
    finally:
        client.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="J0 bring-up probe for the OpenPLC heartbeat program.")
    parser.add_argument("host", help="IP address of the Pi running OpenPLC Runtime v4")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--link", choices=LINK_TYPES, required=True,
                        help="physical link between PC and Pi, stored in the report")
    parser.add_argument("--window", type=float, default=DEFAULT_HEARTBEAT_WINDOW_S,
                        help="heartbeat observation window in seconds")
    parser.add_argument("--rtt-samples", type=int, default=DEFAULT_RTT_SAMPLES,
                        help="number of Modbus reads for the RTT sample (0 to skip)")
    parser.add_argument("--out", type=Path, help="write the report as JSON to this file")
    args = parser.parse_args(argv)

    try:
        report = run_probe(args.host, args.port, heartbeat_window_s=args.window,
                           rtt_samples=args.rtt_samples, link=args.link)
    except (ProbeError, ValueError) as exc:
        print(f"ECHEC: {exc}", file=sys.stderr)
        return 1

    hb = report.heartbeat
    print(f"heartbeat : +{hb.count_delta} scans in {hb.window_s:.3f} s "
          f"-> about {hb.estimated_period_ms:.3f} ms per scan")
    print(f"echo      : OK for {', '.join(f'0x{v:04X}' for v in report.echo_values_checked)}")
    if report.rtt:
        r = report.rtt
        print(f"RTT (PC, {report.link}) : n={r.samples} min={r.min_us:.0f} median={r.median_us:.0f} "
              f"mean={r.mean_us:.0f} sd={r.stdev_us:.0f} p99={r.p99_us:.0f} max={r.max_us:.0f} us")
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(asdict(report), indent=2), encoding="utf-8")
        print(f"report    : {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
