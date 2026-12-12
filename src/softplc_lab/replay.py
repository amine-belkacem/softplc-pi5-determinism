"""Record what a PLC program sees and does on the register map, and replay it (F16).

A recording holds, for every scan, the register values of docs/IO_MAP.md as
they are on the wire: the input bits, the input registers, the output bits and
the output registers. Any ST program that uses the same register map can be
replayed on its inputs, scan by scan, and its outputs compared with the
recorded ones.

    softplc-replay record --scenario scenarios/run.toml --seconds 60 --out run.csv
    softplc-replay st --recording run.csv --program ProductionMain plc/production/pous/**/*.st

``record`` runs the live simulator driven by the Python reference sequence,
which then sees the registers exactly as a PLC does (levels rounded to their
Modbus counts). ``st`` compiles the program with STruC++, links it with a
small C++ driver that writes the inputs through the program's located
variables (the table OpenPLC itself binds), runs one scan per row and reads
the outputs back. Applying the inputs between scans is exact; replay on
OpenPLC, where polling is not synchronous with the scan, comes later.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

from . import io_map as io
from .simulator import Scenario, Simulator

FORMAT = "softplc-io/1"
COUNTER_MOD = 1 << 16

IN_BITS = tuple(io.signals_in(io.Table.INPUT_BIT))
IN_WORDS = tuple(io.signals_in(io.Table.INPUT_WORD))
OUT_BITS = tuple(io.signals_in(io.Table.OUTPUT_BIT))
OUT_WORDS = tuple(io.signals_in(io.Table.OUTPUT_WORD))
COLUMNS = (
    ("scan", "ix")
    + tuple(f"iw{s.address}" for s in IN_WORDS)
    + ("qx",)
    + tuple(f"qw{s.address}" for s in OUT_WORDS)
)


@dataclasses.dataclass(frozen=True)
class Row:
    """One scan. Bit i of ``ix``/``qx`` is the bit at Modbus address i."""

    scan: int
    ix: int
    iw: tuple[int, ...]
    qx: int
    qw: tuple[int, ...]

    def fields(self) -> tuple[int, ...]:
        return (self.scan, self.ix, *self.iw, self.qx, *self.qw)

    @classmethod
    def parse(cls, values: list[int]) -> Row:
        n_iw, n_qw = len(IN_WORDS), len(OUT_WORDS)
        if len(values) != 3 + n_iw + n_qw:
            raise ValueError(f"expected {3 + n_iw + n_qw} columns, got {len(values)}")
        iw = tuple(values[2 : 2 + n_iw])
        return cls(values[0], values[1], iw, values[2 + n_iw], tuple(values[3 + n_iw :]))


def write(path: Path, rows: list[Row], meta: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as f:
        f.write("# " + json.dumps({"format": FORMAT, **meta}, sort_keys=True) + "\n")
        f.write(",".join(COLUMNS) + "\n")
        for r in rows:
            f.write(",".join(str(v) for v in r.fields()) + "\n")


def read(path: Path) -> tuple[dict, list[Row]]:
    meta: dict = {}
    rows = []
    with path.open(encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                meta = json.loads(line[1:])
                continue
            if line.startswith("scan"):
                if tuple(line.split(",")) != COLUMNS:
                    raise ValueError(f"{path}: columns {line} differ from this register map")
                continue
            rows.append(Row.parse([int(v) for v in line.split(",")]))
    if meta.get("format") != FORMAT:
        raise ValueError(f"{path}: not a {FORMAT} recording")
    return meta, rows


# --- recording -----------------------------------------------------------------


def _signed(signal: io.Analog, register: int) -> int:
    return register - 0x10000 if signal.signed and register >= 0x8000 else register


def plc_view(inp, sim_alive: int):
    """The inputs as a PLC decodes them from its registers, and those registers."""
    from .simulator import input_bits, input_words

    words = input_words(inp, sim_alive)
    seen = dataclasses.replace(
        inp,
        level_fill=io.LEVEL_FILL.decode(words[io.LEVEL_FILL.address]),
        level_check=io.LEVEL_CHECK.decode(words[io.LEVEL_CHECK.address]),
        level_tank=io.LEVEL_TANK.decode(words[io.LEVEL_TANK.address]),
    )
    ix = sum(1 << i for i, b in enumerate(input_bits(seen)) if b)
    return seen, ix, tuple(words)


def record(scenario: Scenario, seconds: float, in_flight_m: float | None = None) -> tuple[dict, list[Row]]:
    """Run the reference sequence on ``scenario`` and record every scan.

    ``in_flight_m`` replaces the liquid-in-flight value of the sort decision
    (the bench value of the PLC program under test); the plant is unchanged.
    """
    from .simulator import output_registers

    sim = Simulator(scenario, driver="reference")
    ref = sim.reference
    if in_flight_m is not None:
        p = ref.p
        ref.p = dataclasses.replace(p, sorting=dataclasses.replace(p.sorting, in_flight_m=in_flight_m))
    scan = ref.scan
    rows: list[Row] = []

    def recorded_scan(inp):
        seen, ix, iw = plc_view(inp, sim.sim_alive)
        out = scan(seen)
        k = len(rows) + 1
        coils, words = output_registers(out, k % COUNTER_MOD)
        qx = sum(1 << i for i, b in enumerate(coils) if b)
        rows.append(Row(k, ix, iw, qx, tuple(words)))
        return out

    ref.scan = recorded_scan
    for _ in range(round(seconds / sim.dt)):
        sim.tick()
    meta = {
        "source": "reference sequence (softplc_lab.sequence), live simulator",
        "seed": scenario.seed,
        "seconds": seconds,
        "setpoint_m": ref.setpoint_m,
        "in_flight_m": ref.p.sorting.in_flight_m,
        "bottles_good": sum(not b.s2_rejected for b in ref.bottles),
        "bottles_rejected": sum(b.s2_rejected for b in ref.bottles),
        "plc_alive": "scans run so far, mod 65536",
    }
    return meta, rows


# --- one scan per step: the gated program --------------------------------------

# Two registers appended after the map, used by the replay only: the PC gives
# the step number, the PLC answers with the last step it executed. They are
# not part of docs/IO_MAP.md: the production program never sees them.
STEP_IW = len(IN_WORDS)  # %IW4
ACK_QW = len(OUT_WORDS)  # %QW2


def gate_program(text: str, name: str = "ReplayMain") -> str:
    """Wrap a PROGRAM so that its body runs once per new replay step.

    The body is the code after the program's last END_VAR. It runs only on
    the scan where the step register changes, then the step is copied to
    the acknowledgement register. Between steps the located outputs keep
    their values, so the PLC holds the outputs of the last executed step.
    """
    import re

    m = re.search(r"^\s*PROGRAM\s+(\w+)", text, re.M)
    if not m:
        raise ValueError("no PROGRAM in the source")
    end = re.search(r"^\s*END_PROGRAM\b", text, re.M)
    last_var = list(re.finditer(r"^\s*END_VAR\b.*$", text[: end.start()], re.M))
    if not last_var:
        raise ValueError("the PROGRAM has no VAR block")
    first_var = re.search(r"^\s*VAR\s*$", text[m.end() : end.start()], re.M)
    if not first_var:
        raise ValueError("the PROGRAM needs a plain VAR block for the replay registers")
    body_start = last_var[-1].end()
    body = text[body_start : end.start()]
    var_line_end = m.end() + first_var.end()
    extra = (
        f"\n    replay_step AT %IW{STEP_IW} : UINT;   (* replay only: step number from the PC *)\n"
        f"    replay_ack  AT %QW{ACK_QW} : UINT;   (* replay only: last step executed *)\n"
        "    replay_last : UINT;"
    )
    head = text[: m.start()] + "PROGRAM " + name + text[m.end() : var_line_end] + extra + text[var_line_end:body_start]
    indented = "\n".join(("  " + line) if line.strip() else line for line in body.splitlines())
    return (
        head
        + "\n  (* Replay: the original body runs once per new step (softplc_lab.replay). *)\n"
        + "  IF replay_step <> replay_last THEN"
        + indented
        + "\n    replay_last := replay_step;\n    replay_ack := replay_step;\n  END_IF;\n"
        + text[end.start() :]
    )


# --- replay with STruC++ ----------------------------------------------------------


DRIVER = r"""// Generated by softplc_lab.replay: one scan per input row, through the
// program's located variables (the descriptor table OpenPLC binds).
#include "{header}"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>

using namespace strucpp;

static const int N_IW = {n_iw};
static const int N_QW = {n_qw};
static const int STEP_IW = {step_iw};

int main(int argc, char** argv) {{
    if (argc != 3) {{ std::fprintf(stderr, "usage: replay IN OUT\n"); return 2; }}
    FILE* in = std::fopen(argv[1], "r");
    FILE* out = std::fopen(argv[2], "w");
    if (!in || !out) {{ std::fprintf(stderr, "cannot open files\n"); return 2; }}
    static Program_{program} prog;
    char line[1024];
    long rows = 0;
    while (std::fgets(line, sizeof line, in)) {{
        if (line[0] < '0' || line[0] > '9') continue;  // header and comments
        long long v[3 + N_IW + N_QW];
        int n = 0;
        char* p = line;
        while (n < 3 + N_IW + N_QW) {{
            char* end;
            v[n++] = std::strtoll(p, &end, 10);
            if (*end != ',') break;
            p = end + 1;
        }}
        if (n != 3 + N_IW + N_QW) {{ std::fprintf(stderr, "bad row %ld\n", rows + 1); return 2; }}
        unsigned long long ix = (unsigned long long)v[1];
        for (uint32_t i = 0; i < locatedVarsCount; ++i) {{
            const LocatedVar& d = locatedVars[i];
            if (d.area != LocatedArea::Input) continue;
            if (d.size == LocatedSize::Bit) {{
                *static_cast<bool*>(d.pointer) = (ix >> (d.byte_index * 8 + d.bit_index)) & 1u;
            }} else if (d.size == LocatedSize::Word && d.byte_index < N_IW) {{
                uint16_t w = (uint16_t)v[2 + d.byte_index];
                std::memcpy(d.pointer, &w, 2);
            }} else if (d.size == LocatedSize::Word && d.byte_index == STEP_IW) {{
                uint16_t w = (uint16_t)v[0];  // replay step = scan number (gated programs)
                std::memcpy(d.pointer, &w, 2);
            }}
        }}
        prog.run();
        unsigned long long qx = 0;
        uint16_t qw[N_QW] = {{0}};
        for (uint32_t i = 0; i < locatedVarsCount; ++i) {{
            const LocatedVar& d = locatedVars[i];
            if (d.area != LocatedArea::Output) continue;
            if (d.size == LocatedSize::Bit) {{
                if (*static_cast<bool*>(d.pointer)) qx |= 1ull << (d.byte_index * 8 + d.bit_index);
            }} else if (d.size == LocatedSize::Word && d.byte_index < N_QW) {{
                std::memcpy(&qw[d.byte_index], d.pointer, 2);
            }}
        }}
        std::fprintf(out, "%lld,%llu", v[0], qx);
        for (int k = 0; k < N_QW; ++k) std::fprintf(out, ",%u", (unsigned)qw[k]);
        std::fprintf(out, "\n");
        ++rows;
    }}
    std::fclose(out);
    std::fprintf(stderr, "replayed %ld scans\n", rows);
    return 0;
}}
"""


def _strucpp() -> str:
    exe = os.environ.get("STRUCPP") or shutil.which("strucpp")
    if not exe:
        raise FileNotFoundError("strucpp not found: put it on PATH or set STRUCPP")
    return exe


def _runtime_include(strucpp: str) -> Path:
    """The STruC++ runtime headers, found next to the compiler or below it."""
    env = os.environ.get("STRUCPP_INCLUDE")
    if env:
        return Path(env)
    here = Path(strucpp).resolve().parent
    for base in (here, *here.parents[:3]):
        for hit in base.rglob("iec_located.hpp"):
            if "runtime" in hit.parts:
                return hit.parent
    raise FileNotFoundError("STruC++ runtime headers not found: set STRUCPP_INCLUDE")


def build(sources: list[Path], program: str, workdir: Path, gpp: str = "g++") -> Path:
    """Compile ``sources`` with STruC++ and the driver; returns the executable."""
    strucpp = _strucpp()
    workdir.mkdir(parents=True, exist_ok=True)
    cpp = workdir / "program.cpp"
    subprocess.run([strucpp, *map(str, sources), "-o", str(cpp)], check=True, capture_output=True, text=True)
    driver = workdir / "driver.cpp"
    driver.write_text(
        DRIVER.format(header="program.hpp", program=program.upper(), n_iw=len(IN_WORDS), n_qw=len(OUT_WORDS),
                      step_iw=STEP_IW),
        encoding="utf-8",
    )
    exe = workdir / ("replay.exe" if os.name == "nt" else "replay")
    include = _runtime_include(strucpp)
    cmd = [gpp, "-std=c++17", "-O1", "-I", str(workdir), "-I", str(include), str(cpp), str(driver), "-o", str(exe)]
    done = subprocess.run(cmd, capture_output=True, text=True)
    if done.returncode != 0:
        raise RuntimeError(f"g++ failed:\n{done.stderr[-3000:]}")
    return exe


def run(exe: Path, recording: Path, out: Path) -> list[tuple[int, int, tuple[int, ...]]]:
    subprocess.run([str(exe), str(recording), str(out)], check=True, capture_output=True, text=True)
    got = []
    for line in out.read_text(encoding="utf-8").splitlines():
        v = [int(x) for x in line.split(",")]
        got.append((v[0], v[1], tuple(v[2:])))
    return got


@dataclasses.dataclass(frozen=True)
class Comparison:
    scans: int
    wrong: int
    first_wrong: int | None  # scan number
    detail: str


def compare(rows: list[Row], got: list[tuple[int, int, tuple[int, ...]]]) -> Comparison:
    if len(got) != len(rows):
        return Comparison(len(got), abs(len(rows) - len(got)), None, f"{len(got)} scans replayed, {len(rows)} recorded")
    wrong, first, detail = 0, None, ""
    for r, (scan, qx, qw) in zip(rows, got):
        if scan != r.scan or qx != r.qx or qw != r.qw:
            wrong += 1
            if first is None:
                first = r.scan
                detail = f"scan {r.scan}: got qx={qx} qw={list(qw)}, recorded qx={r.qx} qw={list(r.qw)}"
    return Comparison(len(rows), wrong, first, detail)


# --- replay on OpenPLC ----------------------------------------------------------


def openplc_project(source: Path, program: str, host: str, port: int, out: Path) -> Path:
    """An OpenPLC Editor project that runs ``program`` gated by the replay step.

    Copies the function blocks and device files of ``source``, writes the gated
    program as ReplayMain and a remote device with the two replay registers.
    The result is uploaded like any project (tools/upload_plc.ps1).
    """
    from .openplc_device import device

    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(source / "pous" / "function-blocks", out / "pous" / "function-blocks")
    (out / "pous" / "programs").mkdir(parents=True)
    text = (source / "pous" / "programs" / f"{program}.st").read_text(encoding="utf-8")
    (out / "pous" / "programs" / "ReplayMain.st").write_text(gate_program(text), encoding="utf-8", newline="\n")
    (out / "devices" / "remote").mkdir(parents=True)
    for name in ("configuration.json", "pin-mapping.json"):
        shutil.copy(source / "devices" / name, out / "devices" / name)
    dev = device(host, port, extra_words=("step", "ack"))
    (out / "devices" / "remote" / "simulator.json").write_text(json.dumps(dev, indent=2) + "\n", encoding="utf-8")
    proj = json.loads((source / "project.json").read_text(encoding="utf-8"))
    proj["meta"]["name"] = "replay"
    for inst in proj["data"]["configuration"]["resource"]["instances"]:
        inst["program"] = "ReplayMain"
    (out / "project.json").write_text(json.dumps(proj, indent=2) + "\n", encoding="utf-8")
    return out


class ReplayServer:
    """The register map plus the replay registers, served to OpenPLC's master."""

    def __init__(self, host: str, port: int) -> None:
        import asyncio
        import threading

        from pymodbus.datastore import ModbusDeviceContext, ModbusSequentialDataBlock, ModbusServerContext
        from pymodbus.server import ModbusTcpServer

        # Blocks start at 1: pymodbus 3.11 adds 1 to every address (as in simulator.py).
        self.device = ModbusDeviceContext(
            di=ModbusSequentialDataBlock(1, [False] * len(IN_BITS)),
            ir=ModbusSequentialDataBlock(1, [0] * (len(IN_WORDS) + 1)),
            co=ModbusSequentialDataBlock(1, [False] * len(OUT_BITS)),
            hr=ModbusSequentialDataBlock(1, [0] * (len(OUT_WORDS) + 1)),
        )
        self._loop = asyncio.new_event_loop()
        self._stop = threading.Event()
        ready = threading.Event()

        async def serve():
            ctx = ModbusServerContext(devices=self.device, single=True)
            server = ModbusTcpServer(ctx, address=(host, port))
            await server.serve_forever(background=True)
            ready.set()
            while not self._stop.is_set():
                await asyncio.sleep(0.05)
            await server.shutdown()

        def run():
            asyncio.set_event_loop(self._loop)
            self._loop.run_until_complete(serve())

        self._thread = threading.Thread(target=run, name="replay-modbus", daemon=True)
        self._thread.start()
        if not ready.wait(5.0):
            raise RuntimeError("the Modbus server did not start")

    def set_inputs(self, row: Row) -> None:
        self.device.setValues(2, 0, [bool((row.ix >> i) & 1) for i in range(len(IN_BITS))])
        self.device.setValues(4, 0, list(row.iw))

    def set_step(self, step: int) -> None:
        self.device.setValues(4, STEP_IW, [step & 0xFFFF])

    def ack(self) -> int:
        return self.device.getValues(3, ACK_QW, 1)[0]

    def outputs(self) -> tuple[int, tuple[int, ...]]:
        coils = self.device.getValues(1, 0, len(OUT_BITS))
        qx = sum(1 << i for i, b in enumerate(coils) if b)
        return qx, tuple(self.device.getValues(3, 0, len(OUT_WORDS)))

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5.0)


def replay_openplc(
    rows: list[Row], server: ReplayServer, settle_s: float = 0.05, ack_timeout_s: float = 2.0,
    first_timeout_s: float = 60.0, progress=None,
) -> list[tuple[int, int, tuple[int, ...]]]:
    """Step through ``rows``: inputs, wait, step, wait for the PLC's ack, wait, outputs.

    The waits cover the Modbus master polling each table on its own cycle:
    inputs are in place before the step number changes, and the coils of the
    executed step have been written before they are read.
    """
    import time

    got = []
    for i, row in enumerate(rows):
        if row.scan > 0xFFFF:
            raise ValueError("more than 65535 steps: the step register would wrap")
        server.set_inputs(row)
        time.sleep(settle_s)
        server.set_step(row.scan)
        limit = time.perf_counter() + (first_timeout_s if i == 0 else ack_timeout_s)
        while server.ack() != row.scan:
            if time.perf_counter() > limit:
                raise TimeoutError(f"no acknowledgement of step {row.scan} (last ack {server.ack()})")
            time.sleep(0.002)
        time.sleep(settle_s)
        qx, qw = server.outputs()
        got.append((row.scan, qx, qw))
        if progress and row.scan % 100 == 0:
            progress(row.scan)
    return got


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    rec = sub.add_parser("record", help="record the reference sequence on a scenario")
    rec.add_argument("--scenario", type=Path, required=True)
    rec.add_argument("--seconds", type=float, required=True)
    rec.add_argument("--in-flight", type=float, metavar="M", help="sort decision's liquid in flight, m")
    rec.add_argument("--out", type=Path, required=True)
    st = sub.add_parser("st", help="replay a recording on an ST program with STruC++")
    st.add_argument("--recording", type=Path, required=True)
    st.add_argument("--program", required=True, help="PROGRAM name in the ST sources")
    st.add_argument("--gpp", default=os.environ.get("GPP", "g++"))
    st.add_argument("--workdir", type=Path, default=Path("build/replay"))
    st.add_argument("--out", type=Path, help="where to write the replayed outputs")
    st.add_argument("sources", type=Path, nargs="+")
    proj = sub.add_parser("openplc-project", help="write the OpenPLC project that replays a program")
    proj.add_argument("--source", type=Path, default=Path("plc/production"))
    proj.add_argument("--program", default="ProductionMain")
    proj.add_argument("--host", required=True, help="this PC, as the Pi reaches it")
    proj.add_argument("--port", type=int, default=5020)
    proj.add_argument("--out", type=Path, default=Path("build/openplc_replay"))
    op = sub.add_parser("openplc", help="replay a recording on OpenPLC (after uploading openplc-project)")
    op.add_argument("--recording", type=Path, required=True)
    op.add_argument("--limit", type=int, help="replay only the first N scans")
    op.add_argument("--host", default="0.0.0.0")
    op.add_argument("--port", type=int, default=5020)
    op.add_argument("--settle", type=float, default=0.05, metavar="S")
    op.add_argument("--out", type=Path, required=True, help="replayed outputs (CSV)")
    args = ap.parse_args(argv)

    if args.cmd == "openplc-project":
        out = openplc_project(args.source, args.program, args.host, args.port, args.out)
        print(f"wrote {out}: upload it, then run softplc-replay openplc")
        return 0

    if args.cmd == "openplc":
        _, rows = read(args.recording)
        rows = rows[: args.limit] if args.limit else rows
        server = ReplayServer(args.host, args.port)
        print(f"replay server on {args.host}:{args.port}, {len(rows)} steps; waiting for OpenPLC")
        try:
            got = replay_openplc(rows, server, args.settle, progress=lambda k: print(f"  step {k}", flush=True))
        finally:
            server.close()
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text("".join(f"{k},{qx},{','.join(map(str, qw))}\n" for k, qx, qw in got), encoding="utf-8")
        c = compare(rows, got)
        if c.wrong:
            print(f"ECHEC {c.wrong} of {c.scans} steps differ, first: {c.detail}")
            return 1
        print(f"OK {c.scans} steps on OpenPLC, every output equal to the recording")
        return 0

    if args.cmd == "record":
        meta, rows = record(Scenario.load(args.scenario), args.seconds, args.in_flight)
        meta["scenario"] = args.scenario.name
        write(args.out, rows, meta)
        print(f"recorded {len(rows)} scans to {args.out}: {meta['bottles_good']} good, "
              f"{meta['bottles_rejected']} rejected")
        return 0

    _, rows = read(args.recording)
    exe = build(args.sources, args.program, args.workdir, args.gpp)
    out = args.out or args.workdir / "replayed.csv"
    c = compare(rows, run(exe, args.recording, out))
    if c.wrong:
        print(f"ECHEC {c.wrong} of {c.scans} scans differ, first: {c.detail}")
        return 1
    print(f"OK {c.scans} scans, every output equal to the recording")
    return 0


if __name__ == "__main__":
    sys.exit(main())
