"""Live view of the line in a browser (F11). It only reads.

A small HTTP server hands out the page and the 100 ms trace samples the
simulator already keeps (trace.py). The page polls every 100 ms. The server
has GET routes only and no handle on the process: whatever a browser sends,
the run is the same (tests/test_view.py checks the trace fingerprint with the
view on and off).

The same page replays a recorded trace file with no server behind it: that is
the online demo of F12.
"""

from __future__ import annotations

import json
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib import resources
from typing import TYPE_CHECKING
from urllib.parse import parse_qs, urlparse

from . import trace

if TYPE_CHECKING:
    from .simulator import Simulator

MAX_BATCH = 50  # samples per answer: 5 s, enough to catch up after a stall
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/view.js": ("view.js", "text/javascript; charset=utf-8"),
}


def static_file(name: str) -> bytes:
    return resources.files("softplc_lab").joinpath("viewer", name).read_bytes()


class LiveView:
    def __init__(self, sim: Simulator, host: str = "127.0.0.1", port: int = 8080) -> None:
        self.sim = sim
        self._header = trace.header(sim, sim.scenario_name)
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args) -> None:  # quiet: 10 requests per second
                pass

            def _send(self, body: bytes, ctype: str, status: HTTPStatus = HTTPStatus.OK) -> None:
                self.send_response(status)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:
                url = urlparse(self.path)
                if url.path in STATIC:
                    name, ctype = STATIC[url.path]
                    return self._send(static_file(name), ctype)
                if url.path == "/header":
                    return self._send(json.dumps(view._header).encode(), "application/json")
                if url.path == "/samples":
                    try:
                        start = int(parse_qs(url.query).get("from", ["0"])[0])
                    except ValueError:
                        return self._send(b"bad 'from'", "text/plain", HTTPStatus.BAD_REQUEST)
                    return self._send(json.dumps(view.batch(start)).encode(), "application/json")
                return self._send(b"not found", "text/plain", HTTPStatus.NOT_FOUND)

            def _refuse(self) -> None:
                # Read the body first: closing on unread data resets the connection.
                self.rfile.read(int(self.headers.get("Content-Length") or 0))
                self._send(b"read only", "text/plain", HTTPStatus.METHOD_NOT_ALLOWED)

            do_POST = do_PUT = do_DELETE = do_PATCH = _refuse

        self._httpd = ThreadingHTTPServer((host, port), Handler)
        self._httpd.daemon_threads = True
        self.url = f"http://{host}:{self._httpd.server_address[1]}/"

    def batch(self, start: int) -> dict:
        """Samples from index ``start``, newest last. A view far behind jumps ahead."""
        samples = self.sim.samples
        end = len(samples)
        start = max(0, min(start, end), end - MAX_BATCH)
        return {"next": end, "samples": samples[start:end]}

    def start(self) -> LiveView:
        self._thread = threading.Thread(target=self._httpd.serve_forever, name="view", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        self._thread.join(5.0)
