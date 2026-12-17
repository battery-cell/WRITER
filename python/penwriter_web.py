"""Local HTTP Web UI bridge for PenWriter over USB serial (MKS Gen V1.4 / SKR V1.4 / ESP32).

Serves the interactive whiteboard UI from src/web_ui.h on http://127.0.0.1:8080
and translates every Web UI request into USB-serial commands via PenWriterSerial.
"""

from __future__ import annotations

import json
import re
import sys
import threading
import time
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
    # Chain status polls sequentially so slow serial replies never pile up overlapping requests
    html = html.replace(
        "refresh();\nsetInterval(refresh, 450);",
        "(async function pollLoop(){ await refresh(); setTimeout(pollLoop, 450); })();",
    )
    html = html.replace(
        "refresh();\r\nsetInterval(refresh, 450);",
        "(async function pollLoop(){ await refresh(); setTimeout(pollLoop, 450); })();",
    )
    return html.encode("utf-8")


_CLIENT_DISCONNECT_ERRORS = (
    BrokenPipeError,
    ConnectionResetError,
    ConnectionAbortedError,
)


class _QuietThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request: Any, client_address: Any) -> None:
        _, exc, _ = sys.exc_info()
        if isinstance(exc, _CLIENT_DISCONNECT_ERRORS):
            return
        super().handle_error(request, client_address)


def create_web_server(
    client: PenWriterSerial,
    host: str = "127.0.0.1",
    port: int = 8080,
    ui_html: Optional[bytes] = None,
) -> ThreadingHTTPServer:
    """Create a ThreadingHTTPServer bridging the PenWriter Web UI to `client`."""
    page_html = ui_html if ui_html is not None else load_web_ui_html()
    status_cache_lock = threading.Lock()
    status_poll_lock = threading.Lock()
    last_status: Dict[str, Any] = {}
    last_status_ts = 0.0
    cache_fresh_until = 0.0
    STATUS_CACHE_TTL = 0.2
    STATUS_STALE_FALLBACK_MAX = 3.0

    def invalidate_status_cache() -> None:
        nonlocal cache_fresh_until
        with status_cache_lock:
            cache_fresh_until = 0.0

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
            try:
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
            except _CLIENT_DISCONNECT_ERRORS:
                self.close_connection = True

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
            low = msg.lower()
            if "busy" in low:
                self._send(HTTPStatus.CONFLICT, msg)
            elif "timeout" in low:
                self._send(HTTPStatus.GATEWAY_TIMEOUT, msg)
            elif "not connected" in low or "serial error" in low:
                self._send(HTTPStatus.SERVICE_UNAVAILABLE, msg)
            elif any(w in low for w in ("unreachable", "invalid", "empty", "limit", "usage", "out of")):
                self._send(HTTPStatus.BAD_REQUEST, msg)
            else:
                self._send(HTTPStatus.INTERNAL_SERVER_ERROR, msg)

        def _get_status(self) -> Dict[str, Any]:
            nonlocal last_status_ts, cache_fresh_until
            now = time.monotonic()
            with status_cache_lock:
                if last_status and now < cache_fresh_until:
                    return dict(last_status)

            # Never queue up multiple concurrent STATUS JSON polls over serial
            if not status_poll_lock.acquire(blocking=False):
                with status_cache_lock:
                    if last_status and (now - last_status_ts) < STATUS_STALE_FALLBACK_MAX:
                        return dict(last_status)
                raise PenWriterError("Timeout waiting for in-flight status poll")

            try:
                now = time.monotonic()
                with status_cache_lock:
                    if last_status and now < cache_fresh_until:
                        return dict(last_status)

                st = client.status(timeout=2.0)
                st["wifiMode"] = "USB"
                st["ip"] = str(client.port or "serial")
                st["host"] = str(st.get("board", client.board_name))
                done_ts = time.monotonic()
                with status_cache_lock:
                    last_status.clear()
                    last_status.update(st)
                    last_status_ts = done_ts
                    cache_fresh_until = done_ts + STATUS_CACHE_TTL
                return st
            finally:
                status_poll_lock.release()

        def do_GET(self) -> None:
            path = urllib.parse.urlsplit(self.path).path
            args = self._query_params()

            try:
                if path == "/":
                    self._send(HTTPStatus.OK, page_html, "text/html; charset=utf-8")
                    return

                if path == "/status":
                    st = self._get_status()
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
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, msg or "Stopped")
                    return

                if path == "/home":
                    axis = args.get("axis") or None
                    client.home(axis=axis, wait=False)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/park":
                    client.park(wait=False)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/motors":
                    en = args.get("en", "1") != "0"
                    msg = client.set_motors(en)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, msg)
                    return

                if path == "/zero":
                    j1 = float(args.get("j1", "-90"))
                    j2 = float(args.get("j2", "0"))
                    msg = client.zero(j1, j2)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, msg)
                    return

                if path == "/pen":
                    down = args.get("down", "0") == "1"
                    client.set_pen(down, wait=False)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/pen_test":
                    us = int(args.get("us", "0"))
                    if us < 500 or us > 2500:
                        self._send(HTTPStatus.BAD_REQUEST, "Pulse must be 500..2500 us")
                        return
                    client.pen_test(us)
                    invalidate_status_cache()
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
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/jog":
                    dx = float(args.get("dx", "0"))
                    dy = float(args.get("dy", "0"))
                    client.jog(dx, dy, wait=False)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/joints":
                    j1 = float(args.get("j1", "-90"))
                    j2 = float(args.get("j2", "0"))
                    client.joints(j1, j2, wait=False)
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path == "/write":
                    self._handle_write(args)
                    return

                if path == "/wifi/scan":
                    self._send(
                        HTTPStatus.NOT_IMPLEMENTED,
                        "Wi-Fi is not used in USB serial mode",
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
                    invalidate_status_cache()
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
                    invalidate_status_cache()
                    self._send(HTTPStatus.OK, "OK")
                    return

                if path in ("/wifi/save", "/wifi/forget"):
                    self._send(
                        HTTPStatus.NOT_IMPLEMENTED,
                        "Wi-Fi is not used in USB serial mode",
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
            invalidate_status_cache()
            self._send(HTTPStatus.OK, "OK")

    server = _QuietThreadingHTTPServer((host, port), PenWriterHandler)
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
