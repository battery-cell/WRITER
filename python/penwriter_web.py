"""Local HTTP Web UI bridge for PenWriter over USB serial (SKR V1.4 / ESP32).

Serves the interactive whiteboard UI from src/web_ui.h on http://127.0.0.1:8080
and translates every Web UI request into USB-serial commands via PenWriterSerial.
"""

from __future__ import annotations

import json
import re
import threading
import urllib.parse
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Optional

from penwriter_serial import (
    CONFIG_KEYS,
    PenWriterError,
    PenWriterSerial,
    parse_paths_string,
)


REPO_ROOT = Path(__file__).resolve().parent.parent
WEB_UI_HEADER = REPO_ROOT / "src" / "web_ui.h"


def load_web_ui_html() -> bytes:
    """Extract the HTML document from src/web_ui.h and adapt labels for USB Serial mode."""
    if not WEB_UI_HEADER.exists():
        raise FileNotFoundError(f"Could not find {WEB_UI_HEADER}")
    raw = WEB_UI_HEADER.read_text(encoding="utf-8")
    m = re.search(r'R"rawliteral\((.*)\)rawliteral";', raw, flags=re.DOTALL)
    if not m:
        raise ValueError(f"Could not locate rawliteral HTML block in {WEB_UI_HEADER}")
    html = m.group(1)

    # Adapt ESP32-specific copy for USB-serial host mode while preserving all DOM IDs
    html = html.replace("Settings &amp; Wi-Fi", "Settings")
    html = html.replace("(Saved to Flash)", "(Synced over USB)")
    html = html.replace(
        '<div class="card">\n        <h2>Wi-Fi Setup</h2>',
        '<div class="card" style="display:none">\n        <h2>Wi-Fi Setup</h2>',
    )
    return html.encode("utf-8")


def create_web_server(
    client: PenWriterSerial,
    host: str = "127.0.0.1",
    port: int = 8080,
) -> ThreadingHTTPServer:
    """Create a ThreadingHTTPServer bridging the PenWriter Web UI to `client`."""
    ui_html = load_web_ui_html()
    status_cache_lock = threading.Lock()
    last_status: Dict[str, Any] = {}

    class PenWriterHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args: Any) -> None:
            # Keep terminal output quiet unless debugging
            pass

        def _send(
            self,
            code: int,
            body: bytes | str,
            content_type: str = "text/plain; charset=utf-8",
        ) -> None:
            data = body.encode("utf-8") if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _read_form_body(self) -> Dict[str, str]:
            length = int(self.headers.get("Content-Length", "0") or "0")
            raw = self.rfile.read(length).decode("utf-8", errors="replace") if length > 0 else ""
            parsed = urllib.parse.parse_qs(raw, keep_blank_values=True)
            return {k: vals[0] for k, vals in parsed.items() if vals}

        def _query_params(self) -> Dict[str, str]:
            qs = urllib.parse.urlsplit(self.path).query
            parsed = urllib.parse.parse_qs(qs, keep_blank_values=True)
            return {k: vals[0] for k, vals in parsed.items() if vals}

        def _handle_error(self, exc: Exception) -> None:
            msg = str(exc) or "Error"
            if "busy" in msg.lower():
                self._send(HTTPStatus.CONFLICT, msg)
            elif any(w in msg.lower() for w in ("unreachable", "invalid", "empty", "limit", "usage", "out of")):
                self._send(HTTPStatus.BAD_REQUEST, msg)
            else:
                self._send(HTTPStatus.INTERNAL_SERVER_ERROR, msg)

        def do_GET(self) -> None:
            path = urllib.parse.urlsplit(self.path).path
            args = self._query_params()

            try:
                if path == "/":
                    self._send(HTTPStatus.OK, ui_html, "text/html; charset=utf-8")
                    return

                if path == "/status":
                    st = client.status(timeout=1.5)
                    st["wifiMode"] = "USB"
                    st["ip"] = str(client.port or "serial")
                    st["host"] = str(st.get("board", client.board_name))
                    with status_cache_lock:
                        last_status.clear()
                        last_status.update(st)
                    self._send(
                        HTTPStatus.OK,
                        json.dumps(st),
                        "application/json; charset=utf-8",
                    )
                    return

                if path == "/config":
                    cfg = client.get_config()
                    self._send(
                        HTTPStatus.OK,
                        json.dumps(cfg),
                        "application/json; charset=utf-8",
                    )
                    return

                if path == "/stop":
                    msg = client.stop()
                    self._send(HTTPStatus.OK, msg or "Stopped")
                    return

                if path == "/home":
                    axis = args.get("axis") or None
                    client.home(axis=axis, wait=False)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/park":
                    client.park(wait=False)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/motors":
                    en = args.get("en", "1") != "0"
                    msg = client.set_motors(en)
                    self._send(HTTPStatus.OK, msg)
                    return

                if path == "/zero":
                    j1 = float(args.get("j1", "-90"))
                    j2 = float(args.get("j2", "0"))
                    msg = client.zero(j1, j2)
                    self._send(HTTPStatus.OK, msg)
                    return

                if path == "/pen":
                    down = args.get("down", "0") == "1"
                    client.set_pen(down, wait=False)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/pen_test":
                    us = int(args.get("us", "0"))
                    if us < 500 or us > 2500:
                        self._send(HTTPStatus.BAD_REQUEST, "Pulse must be 500..2500 us")
                        return
                    client.pen_test(us)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/move":
                    x = float(args.get("x", "0"))
                    y = float(args.get("y", "0"))
                    draw = args.get("draw", "0") == "1"
                    if draw:
                        client.line(x, y, wait=False)
                    else:
                        client.move(x, y, wait=False)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/jog":
                    dx = float(args.get("dx", "0"))
                    dy = float(args.get("dy", "0"))
                    client.jog(dx, dy, wait=False)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/joints":
                    j1 = float(args.get("j1", "-90"))
                    j2 = float(args.get("j2", "0"))
                    client.joints(j1, j2, wait=False)
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/write":
                    self._handle_write(args)
                    return

                if path == "/wifi/scan":
                    self._send(
                        HTTPStatus.NOT_IMPLEMENTED,
                        "Wi-Fi is not used on SKR V1.4 (connected over USB serial)",
                    )
                    return

                self._send(HTTPStatus.NOT_FOUND, "Not found")
            except (PenWriterError, ValueError) as exc:
                self._handle_error(exc)

        def do_POST(self) -> None:
            path = urllib.parse.urlsplit(self.path).path
            args = self._query_params()
            args.update(self._read_form_body())

            try:
                if path == "/config":
                    updates: Dict[str, Any] = {}
                    for k in CONFIG_KEYS:
                        if k in args:
                            updates[k] = args[k]
                    msg = client.set_config(updates, persist=True)
                    self._send(HTTPStatus.OK, msg)
                    return

                if path == "/write":
                    self._handle_write(args)
                    return

                if path == "/draw":
                    raw_paths = args.get("paths", "")
                    if not raw_paths:
                        self._send(HTTPStatus.BAD_REQUEST, "No paths provided")
                        return
                    paths = parse_paths_string(raw_paths)
                    auto_home = (args["autoHome"] == "1") if "autoHome" in args else None
                    park_after = (args["parkAfter"] == "1") if "parkAfter" in args else None
                    client.draw_paths(
                        paths, auto_home=auto_home, park_after=park_after, wait=False
                    )
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path in ("/wifi/save", "/wifi/forget"):
                    self._send(
                        HTTPStatus.NOT_IMPLEMENTED,
                        "Wi-Fi is not used on SKR V1.4 (connected over USB serial)",
                    )
                    return

                self._send(HTTPStatus.NOT_FOUND, "Not found")
            except (PenWriterError, ValueError) as exc:
                self._handle_error(exc)

        def _handle_write(self, args: Dict[str, str]) -> None:
            txt = args.get("text", "").strip()
            if not txt:
                self._send(HTTPStatus.BAD_REQUEST, "Text is empty")
                return
            if len(txt) > 512:
                self._send(HTTPStatus.BAD_REQUEST, "Text too long (max 512 chars)")
                return
            x = float(args.get("x", "-120"))
            y = float(args.get("y", "-420"))
            h = float(args.get("h", "25"))
            angle = float(args.get("a", "0"))
            auto_home = (args["autoHome"] == "1") if "autoHome" in args else None
            park_after = (args["parkAfter"] == "1") if "parkAfter" in args else None
            client.write_text(
                txt,
                x=x,
                y=y,
                height=h,
                angle=angle,
                auto_home=auto_home,
                park_after=park_after,
                wait=False,
            )
            self._send(HTTPStatus.OK, "OK")

    server = ThreadingHTTPServer((host, port), PenWriterHandler)
    server.daemon_threads = True
    return server


def serve_web_ui(
    client: PenWriterSerial,
    host: str = "127.0.0.1",
    port: int = 8080,
    open_browser: bool = False,
) -> None:
    """Start the local Web UI bridge and block until Ctrl+C."""
    server = create_web_server(client, host=host, port=port)
    url = f"http://{host}:{port}/"
    print(f"PenWriter Web UI running at {url}")
    print(f"Connected to {client.board_name} on {client.port} @ {client.baudrate} baud")
    print("Press Ctrl+C to stop.")
    if open_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down Web UI...")
    finally:
        server.server_close()
