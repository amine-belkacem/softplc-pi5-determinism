"""Tests for the J0 Modbus probe.

The pure functions are checked against values computed by hand (shown in each
test). The probe itself runs against a fake PLC: a real pymodbus TCP server
on localhost, plus a thread that does what plc/heartbeat/heartbeat.st does.
"""

from __future__ import annotations

import asyncio
import socket
import threading
import time

import pytest
from pymodbus.client import ModbusTcpClient
from pymodbus.datastore import ModbusDeviceContext, ModbusSequentialDataBlock, ModbusServerContext
from pymodbus.server import ModbusTcpServer

from softplc_lab.modbus_probe import (
    HR_ECHO_IN,
    HR_ECHO_OUT,
    HR_HEARTBEAT,
    PlcProbe,
    ProbeError,
    counter_delta,
    expected_echo,
    percentile,
    run_probe,
    summarize_rtt,
)

FC_HOLDING = 3
FAKE_SCAN_PERIOD_S = 0.010


def check(name: str, got, want) -> None:
    assert got == want, f"ECHEC {name}: obtenu={got!r} attendu={want!r}"


# ---------------------------------------------------------------- pure functions

def test_counter_delta_without_wrap():
    # 1500 - 1000 = 500
    check("delta sans debordement", counter_delta(1000, 1500), 500)


def test_counter_delta_across_wrap():
    # 65530 -> 65535 is 5 steps, 65535 -> 0 is 1 step, 0 -> 4 is 4 steps: 5 + 1 + 4 = 10
    check("delta avec debordement", counter_delta(65530, 4), 10)


def test_counter_delta_rejects_out_of_range():
    with pytest.raises(ValueError):
        counter_delta(0, 65536)


@pytest.mark.parametrize(
    ("value", "want"),
    [
        (0x0000, 0xFFFF),  # every bit flips
        (0x1234, 0xEDCB),  # 0001 0010 0011 0100 -> 1110 1101 1100 1011
        (0xA5A5, 0x5A5A),  # 1010 0101 ... -> 0101 1010 ...
        (0xFFFF, 0x0000),
    ],
)
def test_expected_echo_is_16_bit_not(value, want):
    check(f"echo(0x{value:04X})", expected_echo(value), want)


def test_percentile_nearest_rank():
    values = [float(v) for v in range(1, 101)]  # 1..100
    # nearest rank: ceil(100 * 99 / 100) = 99 -> 99th value = 99.0
    check("p99 de 1..100", percentile(values, 99.0), 99.0)
    # ceil(100 * 50 / 100) = 50 -> 50.0
    check("p50 de 1..100", percentile(values, 50.0), 50.0)
    # q = 0 gives the minimum, q = 100 the maximum
    check("p0", percentile(values, 0.0), 1.0)
    check("p100", percentile(values, 100.0), 100.0)


def test_percentile_small_sample_goes_to_max():
    # ceil(10 * 99 / 100) = ceil(9.9) = 10 -> the 10th (largest) value
    check("p99 sur 10 valeurs", percentile([float(v) for v in range(10)], 99.0), 9.0)


def test_summarize_rtt_by_hand():
    samples = [100.0, 200.0, 300.0, 400.0]
    r = summarize_rtt(samples)
    # mean = (100 + 200 + 300 + 400) / 4 = 250
    check("moyenne", r.mean_us, 250.0)
    # median of an even count = (200 + 300) / 2 = 250
    check("mediane", r.median_us, 250.0)
    # sample stdev: deviations -150, -50, 50, 150 -> squares 22500, 2500, 2500, 22500
    # sum 50000, / (n - 1) = 16666.67, sqrt = 129.099...
    assert abs(r.stdev_us - 129.0994) < 1e-3, f"ECHEC ecart-type: obtenu={r.stdev_us} attendu=129.0994"
    check("min", r.min_us, 100.0)
    check("max", r.max_us, 400.0)


# ---------------------------------------------------------------- fake PLC

class FakeHeartbeatPlc:
    """Modbus server + a scan thread that mimics plc/heartbeat/heartbeat.st."""

    def __init__(self, scan_period_s: float = FAKE_SCAN_PERIOD_S, running: bool = True):
        self.port = _free_port()
        self._device = ModbusDeviceContext(hr=ModbusSequentialDataBlock(0, [0] * 2048))
        self._context = ModbusServerContext(devices=self._device, single=True)
        self._scan_period_s = scan_period_s
        self._running = running
        self._stop = threading.Event()
        self._loop = asyncio.new_event_loop()
        self._server: ModbusTcpServer | None = None
        self._threads: list[threading.Thread] = []

    def __enter__(self) -> FakeHeartbeatPlc:
        ready = threading.Event()

        async def start_and_serve() -> None:
            # pymodbus 3.11 grabs the running loop in the constructor, so the
            # server has to be built from inside the loop.
            self._server = ModbusTcpServer(self._context, address=("127.0.0.1", self.port))
            ready.set()
            await self._server.serve_forever()

        def serve() -> None:
            asyncio.set_event_loop(self._loop)
            self._loop.run_until_complete(start_and_serve())

        self._threads.append(threading.Thread(target=serve, daemon=True))
        self._threads.append(threading.Thread(target=self._scan, daemon=True))
        for t in self._threads:
            t.start()
        assert ready.wait(5), "fake PLC server did not start"
        _wait_port(self.port)
        return self

    def __exit__(self, *exc) -> None:
        self._stop.set()
        if self._server is not None:
            asyncio.run_coroutine_threadsafe(self._server.shutdown(), self._loop).result(5)
        for t in self._threads:
            t.join(5)

    def _scan(self) -> None:
        count = 0
        next_wake = time.perf_counter()
        while not self._stop.is_set():
            if self._running:
                count = (count + 1) % 65536
                self._device.setValues(FC_HOLDING, HR_HEARTBEAT, [count])
                echo_in = self._device.getValues(FC_HOLDING, HR_ECHO_IN, 1)[0]
                self._device.setValues(FC_HOLDING, HR_ECHO_OUT, [~echo_in & 0xFFFF])
            next_wake += self._scan_period_s
            time.sleep(max(0.0, next_wake - time.perf_counter()))


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _wait_port(port: int, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.02)
    raise RuntimeError(f"port {port} never opened")


def _connected_probe(port: int) -> tuple[PlcProbe, ModbusTcpClient]:
    client = ModbusTcpClient("127.0.0.1", port=port, timeout=1.0, retries=0)
    assert client.connect(), "ECHEC connexion au faux automate"
    return PlcProbe(client), client


# ---------------------------------------------------------------- probe vs fake PLC

def test_heartbeat_period_is_estimated():
    with FakeHeartbeatPlc() as plc:
        probe, client = _connected_probe(plc.port)
        try:
            hb = probe.check_heartbeat(window_s=1.0)
        finally:
            client.close()
    # 1 s / 10 ms = 100 scans expected. The fake PLC runs on a desktop OS, so
    # only a loose bound makes sense here: 7 to 15 ms per scan.
    assert 7.0 <= hb.estimated_period_ms <= 15.0, (
        f"ECHEC periode estimee: obtenu={hb.estimated_period_ms:.2f} ms attendu=10 ms (+-30 %)"
    )


def test_echo_roundtrip():
    with FakeHeartbeatPlc() as plc:
        probe, client = _connected_probe(plc.port)
        try:
            for value in (0x0000, 0x1234, 0xFFFF):
                probe.check_echo(value)
        finally:
            client.close()


def test_stopped_program_is_reported():
    with FakeHeartbeatPlc(running=False) as plc:
        probe, client = _connected_probe(plc.port)
        try:
            with pytest.raises(ProbeError, match="did not move"):
                probe.check_heartbeat(window_s=0.2)
            with pytest.raises(ProbeError, match="ECHEC echo"):
                probe.check_echo(0x1234, timeout_s=0.2)
        finally:
            client.close()


def test_full_probe_report():
    with FakeHeartbeatPlc() as plc:
        report = run_probe("127.0.0.1", plc.port, heartbeat_window_s=0.5, rtt_samples=50,
                           link="loopback")
    check("nombre d'echantillons RTT", report.rtt.samples, 50)
    check("type de lien", report.link, "loopback")
    assert 0 < report.rtt.min_us <= report.rtt.median_us <= report.rtt.max_us, (
        f"ECHEC ordre min<=mediane<=max: {report.rtt}"
    )


def test_unknown_link_type_is_refused():
    # checked before any connection, so no server is needed
    with pytest.raises(ValueError, match="link must be one of"):
        run_probe("127.0.0.1", 1, heartbeat_window_s=0.1, rtt_samples=0, link="wi-fi")


def test_cli_requires_the_link_type(capsys):
    from softplc_lab.modbus_probe import main
    with pytest.raises(SystemExit) as exc:
        main(["127.0.0.1"])
    check("code de sortie argparse", exc.value.code, 2)
    assert "--link" in capsys.readouterr().err, "ECHEC le message d'erreur doit citer --link"


def test_unreachable_server_is_a_clear_error():
    port = _free_port()  # nothing listens there
    with pytest.raises(ProbeError, match="cannot connect"):
        run_probe("127.0.0.1", port, heartbeat_window_s=0.1, rtt_samples=0, timeout_s=0.3)
