"""End-to-end tests for PenWriter Python serial client & local Web UI bridge."""

from __future__ import annotations

import json
import queue
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

from penwriter_serial import (
    MAX_MKS_PATH_POINTS,
    MAX_MKS_POLYLINES,
    MAX_PTS_LINE_LEN,
    PenWriterError,
    PenWriterSerial,
    parse_paths_string,
)
from penwriter_web import create_web_server


class MockBoardSerial:
    """In-memory simulator implementing the exact PenWriter serial protocol."""

    def __init__(
        self,
        job_delay: float = 0.03,
        board_name: str = "MKS_GEN_V1_4_ATMEGA2560",
        max_points: int = MAX_MKS_PATH_POINTS,
        max_polys: int = MAX_MKS_POLYLINES,
    ) -> None:
        self._rx_lines: "queue.Queue[bytes]" = queue.Queue()
        self.commands: list[str] = []
        self.job_delay = job_delay
        self.board_name = board_name
        self.max_points = max_points
        self.max_polys = max_polys
        self.closed = False
        self.busy = 0
        self.x = 0.0
        self.y = -635.0
        self.j1 = -90.0
        self.j2 = 0.0
        self.pen = 0
        self.enabled = 1
        self.homed = 0
        self.msg = "Ready"
        self.staged_pts = 0
        self.staged_polys = 0
        self.config = {
            "penUpUs": 1000,
            "penDownUs": 1750,
            "penSettleMs": 180,
            "drawSpeed": 45.0,
            "travelSpeed": 60.0,
            "autoHome": 1,
            "parkAfter": 0,
            "l1": 325.0,
            "l2": 310.0,
            "j1Min": -170.0,
            "j1Max": -19.0,
            "j2Min": -145.0,
            "j2Max": 145.0,
            "j1Home": -19.0,
            "j2Home": -145.0,
            "m1Teeth": 19,
            "m2Teeth": 19,
            "microsteps": 16,
            "m1Inv": 0,
            "m2Inv": 0,
        }
        self._stop_flag = False

    def _emit(self, line: str) -> None:
        self._rx_lines.put((line + "\n").encode("utf-8"))

    def readline(self) -> bytes:
        try:
            return self._rx_lines.get(timeout=0.05)
        except queue.Empty:
            return b""

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.closed = True

    def write(self, data: bytes) -> int:
        text = data.decode("utf-8").strip()
        # Enforce LPC1768 128-byte CDC RX ring buffer constraint on PATH/CONFIG lines
        if text.startswith("PATH PTS ") or text.startswith("CONFIG SET "):
            assert len(text) < 120, f"Serial line too long for LPC1768 CDC RX buffer: {len(text)}"
        self.commands.append(text)
        self._handle(text)
        return len(data)

    def _run_async_job(self, label: str, finish_msg: str, on_done=None) -> None:
        self.busy = 1
        self.msg = label
        self._stop_flag = False
        self._emit(f"QUEUED: {label}")

        def _worker() -> None:
            deadline = time.monotonic() + self.job_delay
            while time.monotonic() < deadline:
                if self._stop_flag:
                    self.busy = 0
                    self.msg = "Stopped"
                    self._emit("ERR: Stopped")
                    return
                time.sleep(0.005)
            if on_done:
                on_done()
            self.busy = 0
            self.msg = finish_msg
            self._emit(f"OK: {finish_msg}")

        threading.Thread(target=_worker, daemon=True).start()

    def _handle(self, line: str) -> None:
        parts = line.split(None, 1)
        cmd = parts[0].upper()
        args = parts[1] if len(parts) > 1 else ""

        if cmd == "PING":
            self._emit("PONG")
        elif cmd == "BOARD":
            self._emit(f"BOARD={self.board_name}")
        elif cmd == "STOP":
            self._stop_flag = True
            self.pen = 0
            self.msg = "Stopped"
            self._emit("OK: Stopped")
        elif cmd == "STATUS" and args.upper() == "JSON":
            st = {
                "x": self.x,
                "y": self.y,
                "j1": self.j1,
                "j2": self.j2,
                "pen": self.pen,
                "enabled": self.enabled,
                "homed": self.homed,
                "sw1": 0,
                "sw2": 0,
                "busy": self.busy,
                "progDone": 0,
                "progTotal": 0,
                "board": self.board_name,
                "wifiMode": "USB",
                "ip": "USB",
                "ssid": self.board_name,
                "host": "usb-serial",
                "msg": self.msg,
            }
            self._emit("JSON:" + json.dumps(st))
        elif cmd == "CONFIG" and args.upper() in ("", "JSON"):
            self._emit("JSON:" + json.dumps(self.config))
        elif cmd == "CONFIG" and args.upper().startswith("SET "):
            for tok in args[4:].split():
                k, v = tok.split("=", 1)
                if k in ("drawSpeed", "travelSpeed", "l1", "l2", "j1Min", "j1Max", "j2Min", "j2Max", "j1Home", "j2Home"):
                    self.config[k] = float(v)
                else:
                    self.config[k] = int(float(v))
            self._emit("OK: Settings saved")
        elif self.busy:
            self._emit("ERR: Busy (send STOP to abort)")
        elif cmd == "ENABLE":
            self.enabled = 1
            self._emit("OK: Motors enabled")
        elif cmd == "DISABLE":
            self.enabled = 0
            self._emit("OK: Motors disabled")
        elif cmd == "ZERO":
            j1, j2 = map(float, args.split())
            self.j1, self.j2 = j1, j2
            self.homed = 1
            self._emit("OK: Zeroed")
        elif cmd == "PENTEST":
            self._emit(f"OK: Pen pulse {int(args)} us")
        elif cmd == "HOME":
            self._run_async_job("Homing J1 & J2", "Homing complete", lambda: setattr(self, "homed", 1))
        elif cmd == "PARK":
            self._run_async_job("Parking arm", "Parked")
        elif cmd == "PEN":
            down = 1 if args.upper() == "DOWN" else 0
            self._run_async_job("Pen down" if down else "Pen up", "Pen down" if down else "Pen up", lambda: setattr(self, "pen", down))
        elif cmd in ("MOVE", "LINE"):
            x, y = map(float, args.split())
            if x * x + y * y > 635.0 * 635.0:
                self._emit("ERR: Target unreachable")
                return
            def _set_xy() -> None:
                self.x, self.y = x, y
                self.pen = 1 if cmd == "LINE" else 0
            self._run_async_job("Moving" if cmd == "MOVE" else "Drawing line", "Move complete", _set_xy)
        elif cmd == "JOG":
            dx, dy = map(float, args.split())
            self._run_async_job("Jogging", "Move complete", lambda: (setattr(self, "x", self.x + dx), setattr(self, "y", self.y + dy)))
        elif cmd == "JOINTS":
            j1, j2 = map(float, args.split())
            self._run_async_job("Moving joints", "Joints moved", lambda: (setattr(self, "j1", j1), setattr(self, "j2", j2)))
        elif cmd == "WRITEEX":
            self._run_async_job("Writing text", "Write complete")
        elif cmd in ("G0", "G00", "G1", "G01", "G28", "M3", "M5"):
            self._run_async_job(cmd, f"{cmd} complete")
        elif cmd == "PATH":
            sub_parts = args.split(None, 1)
            sub = sub_parts[0].upper()
            rest = sub_parts[1] if len(sub_parts) > 1 else ""
            if sub in ("BEGIN", "CLEAR"):
                self.staged_pts = 0
                self.staged_polys = 0
                self._emit("OK: Path buffer cleared")
            elif sub == "POLY":
                if self.staged_polys >= self.max_polys:
                    self._emit("ERR: Polyline limit reached")
                    return
                self.staged_polys += 1
                self._emit("OK: Polyline started")
            elif sub == "PTS":
                pts = [p for p in rest.split(";") if p.strip()]
                if self.staged_pts + len(pts) > self.max_points:
                    self._emit("ERR: Invalid points or point limit reached")
                    return
                self.staged_pts += len(pts)
                self._emit("OK")
            elif sub == "RUN":
                if self.staged_pts == 0:
                    self._emit("ERR: Path buffer is empty")
                    return
                self.staged_pts = 0
                self.staged_polys = 0
                self._run_async_job("Drawing sketch", "Sketch complete")
            else:
                self._emit("ERR: Unknown PATH subcommand")
        else:
            self._emit("ERR: Unknown command")


class PenWriterTests(unittest.TestCase):
    def test_mks_gen_v1_4_end_to_end(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg_path = Path(tmpdir) / "penwriter_config.json"
            mock = MockBoardSerial(
                job_delay=0.02,
                board_name="MKS_GEN_V1_4_ATMEGA2560",
                max_points=MAX_MKS_PATH_POINTS,
                max_polys=MAX_MKS_POLYLINES,
            )

            with PenWriterSerial(
                port="/dev/mock_mks",
                serial_obj=mock,
                config_path=cfg_path,
                sync_config=True,
                auto_connect=True,
            ) as client:
                self.assertEqual(client.board_name, "MKS_GEN_V1_4_ATMEGA2560")
                self.assertEqual(client.home(), "Homing complete")
                self.assertEqual(client.move(-50.0, -400.0), "Move complete")
                st = client.status()
                self.assertAlmostEqual(st["x"], -50.0)
                self.assertAlmostEqual(st["y"], -400.0)
                self.assertEqual(st["homed"], 1)

                # Unreachable target raises PenWriterError immediately
                with self.assertRaises(PenWriterError):
                    client.move(999.0, 999.0)

                # Config update chunks cleanly
                client.set_config({"drawSpeed": 55.0, "microsteps": 32, "penUpUs": 1050})
                self.assertTrue(cfg_path.exists())
                saved = json.loads(cfg_path.read_text(encoding="utf-8"))
                self.assertEqual(saved["microsteps"], 32)
                self.assertAlmostEqual(saved["drawSpeed"], 55.0)

                # Multi-line text escaping
                self.assertEqual(client.write_text("LINE 1\nLINE 2", x=-100, y=-400), "Write complete")
                write_cmds = [c for c in mock.commands if c.startswith("WRITEEX ")]
                self.assertTrue(write_cmds[-1].endswith("LINE 1\\nLINE 2"))

                # Large sketch (>160 pts on ATmega2560) splits automatically into batches
                big_poly = [(-100.0 + i * 0.2, -400.0) for i in range(350)]
                self.assertEqual(client.draw_paths([big_poly], auto_home=False, park_after=False), "Sketch complete")
                run_cmds = [c for c in mock.commands if c.startswith("PATH RUN")]
                self.assertEqual(len(run_cmds), 3)
                for c in mock.commands:
                    if c.startswith("PATH PTS "):
                        self.assertLessEqual(len(c), MAX_PTS_LINE_LEN + 25)

                # Many short strokes (>32 polylines on ATmega2560) also split cleanly
                many_strokes = [[(-80.0 + i, -400.0), (-80.0 + i, -410.0)] for i in range(40)]
                mock.commands.clear()
                self.assertEqual(client.draw_paths(many_strokes, auto_home=False, park_after=False), "Sketch complete")
                run_cmds_poly = [c for c in mock.commands if c.startswith("PATH RUN")]
                self.assertEqual(len(run_cmds_poly), 2)

                # G-code streaming
                executed = client.stream_gcode(
                    ["; header comment", "G28", "G0 X0 Y-420 (comment)", "M3", "G1 X20 Y-420", "M5"]
                )
                self.assertEqual(executed, 5)

    def test_skr_config_resync_and_batching(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg_path = Path(tmpdir) / "penwriter_config.json"
            mock = MockBoardSerial(
                job_delay=0.02,
                board_name="SKR_V1_4_LPC1768",
                max_points=400,
                max_polys=64,
            )

            with PenWriterSerial(
                port="/dev/mock_skr",
                serial_obj=mock,
                config_path=cfg_path,
                sync_config=True,
                auto_connect=True,
            ) as client:
                self.assertEqual(client.board_name, "SKR_V1_4_LPC1768")
                client.set_config({"drawSpeed": 55.0, "microsteps": 32})
                big_poly = [(-100.0 + i * 0.2, -400.0) for i in range(450)]
                self.assertEqual(client.draw_paths([big_poly], auto_home=False, park_after=False), "Sketch complete")
                run_cmds = [c for c in mock.commands if c.startswith("PATH RUN")]
                self.assertEqual(len(run_cmds), 2)

            # Reconnecting automatically syncs persisted config back to SKR V1.4 (no onboard EEPROM)
            mock2 = MockBoardSerial(
                job_delay=0.02,
                board_name="SKR_V1_4_LPC1768",
                max_points=400,
                max_polys=64,
            )
            with PenWriterSerial(
                port="/dev/mock_skr",
                serial_obj=mock2,
                config_path=cfg_path,
                sync_config=True,
                auto_connect=True,
            ) as client2:
                cfg2 = client2.get_config()
                self.assertEqual(cfg2["microsteps"], 32)
                self.assertAlmostEqual(cfg2["drawSpeed"], 55.0)

    def test_stop_while_busy(self) -> None:
        mock = MockBoardSerial(job_delay=0.5)
        with PenWriterSerial(
            port="/dev/mock_mks",
            serial_obj=mock,
            config_path=None,
            sync_config=False,
            auto_connect=True,
        ) as client:
            client.home(wait=False)
            st = client.status()
            self.assertEqual(st["busy"], 1)
            msg = client.stop()
            self.assertIn("Stopped", msg)

    def test_web_ui_bridge(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            mock = MockBoardSerial(job_delay=0.02, board_name="MKS_GEN_V1_4_ATMEGA2560")
            with PenWriterSerial(
                port="/dev/mock_mks",
                serial_obj=mock,
                config_path=Path(tmpdir) / "cfg.json",
                sync_config=False,
                auto_connect=True,
            ) as client:
                server = create_web_server(client, host="127.0.0.1", port=0)
                port = server.server_address[1]
                t = threading.Thread(target=server.serve_forever, daemon=True)
                t.start()
                try:
                    base = f"http://127.0.0.1:{port}"

                    # GET / serves adapted whiteboard UI
                    html = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
                    self.assertIn("PenWriter Control", html)
                    self.assertIn("Synced over USB", html)

                    # GET /status returns USB mode + live board telemetry
                    st = json.loads(urllib.request.urlopen(f"{base}/status").read().decode("utf-8"))
                    self.assertEqual(st["wifiMode"], "USB")
                    self.assertEqual(st["ip"], "/dev/mock_mks")
                    self.assertEqual(st["host"], "MKS_GEN_V1_4_ATMEGA2560")

                    # POST /config updates board & returns 200
                    req = urllib.request.Request(
                        f"{base}/config",
                        data=urllib.parse.urlencode({"drawSpeed": "62", "microsteps": "16"}).encode("utf-8"),
                        method="POST",
                    )
                    self.assertEqual(urllib.request.urlopen(req).read().decode("utf-8"), "Settings saved")
                    cfg = json.loads(urllib.request.urlopen(f"{base}/config").read().decode("utf-8"))
                    self.assertAlmostEqual(cfg["drawSpeed"], 62.0)

                    # POST /draw queues sketch
                    req_draw = urllib.request.Request(
                        f"{base}/draw",
                        data=urllib.parse.urlencode(
                            {"paths": "-50,-400;50,-400|50,-420;-50,-420", "autoHome": "0", "parkAfter": "0"}
                        ).encode("utf-8"),
                        method="POST",
                    )
                    self.assertEqual(urllib.request.urlopen(req_draw).read().decode("utf-8"), "OK")
                    client.wait_for_idle(timeout=2.0)

                    # GET /wifi/scan returns HTTP 501 cleanly
                    with self.assertRaises(urllib.error.HTTPError) as ctx:
                        urllib.request.urlopen(f"{base}/wifi/scan")
                    self.assertEqual(ctx.exception.code, 501)
                finally:
                    server.shutdown()
                    server.server_close()

    def test_parse_paths_string(self) -> None:
        parsed = parse_paths_string("-10,-400;10,-400|0,-390;0,-410")
        self.assertEqual(parsed, [[(-10.0, -400.0), (10.0, -400.0)], [(0.0, -390.0), (0.0, -410.0)]])

    def test_avr_bootloader_quiet_wait(self) -> None:
        """Opening a DTR-resetting AVR port stays silent until the bootloader exits."""
        from unittest import mock as umock

        class Stk500v2BootloaderMock(MockBoardSerial):
            def __init__(self) -> None:
                super().__init__(board_name="MKS_GEN_V1_4_ATMEGA2560")
                self.port = None
                self.baudrate = 115200
                self.timeout = 0.1
                self.write_timeout = 2.0
                self.dtr = False
                self.rts = False
                self._boot_deadline = float("inf")
                self._booted = False
                self.tx_during_bootloader = 0

            def open(self) -> None:
                self._boot_deadline = time.monotonic() + 0.25
                self._booted = False

            def reset_input_buffer(self) -> None:
                pass

            def _poll_boot(self) -> None:
                if not self._booted and time.monotonic() >= self._boot_deadline:
                    self._booted = True
                    self._emit("PenWriter ready (MKS_GEN_V1_4_ATMEGA2560). Type HELP for commands.")

            def readline(self) -> bytes:
                self._poll_boot()
                return super().readline()

            def write(self, data: bytes) -> int:
                self._poll_boot()
                if not self._booted:
                    # Simulate STK500v2 bootloader staying alive on serial RX
                    self.tx_during_bootloader += 1
                    self._boot_deadline = time.monotonic() + 0.5
                    return len(data)
                return super().write(data)

        fake_ser = Stk500v2BootloaderMock()
        with umock.patch("penwriter_serial.serial.Serial", return_value=fake_ser):
            with PenWriterSerial(
                port="/dev/mock_avr",
                config_path=None,
                sync_config=False,
                auto_connect=True,
            ) as client:
                self.assertEqual(fake_ser.tx_during_bootloader, 0)
                self.assertEqual(client.board_name, "MKS_GEN_V1_4_ATMEGA2560")

    def test_partial_serial_readline_reassembly(self) -> None:
        """A JSON status line split across read timeouts is reassembled instead of timing out."""

        class ChunkedReadMock(MockBoardSerial):
            def _emit(self, line: str) -> None:
                data = (line + "\n").encode("utf-8")
                if line.startswith("JSON:"):
                    # Split right inside the "JSON:" prefix to simulate a 100ms timeout mid-line
                    self._rx_lines.put(data[:2])
                    self._rx_lines.put(data[2:20])
                    self._rx_lines.put(data[20:])
                else:
                    self._rx_lines.put(data)

        mock = ChunkedReadMock()
        with PenWriterSerial(
            port="/dev/mock_chunked",
            serial_obj=mock,
            config_path=None,
            sync_config=False,
            auto_connect=True,
        ) as client:
            st = client.status(timeout=1.0)
            self.assertEqual(st["board"], "MKS_GEN_V1_4_ATMEGA2560")
            self.assertIn("busy", st)

    def test_web_status_timeout_and_broken_pipe_suppressed(self) -> None:
        """Aborted client sockets and slow/timed-out STATUS JSON do not stack polls or spam BrokenPipeError."""
        import io
        import socket
        from contextlib import redirect_stderr

        class SlowStatusMock(MockBoardSerial):
            def __init__(self) -> None:
                super().__init__()
                self.status_delay = 0.0
                self.drop_status = False
                self.status_requests = 0

            def _handle(self, line: str) -> None:
                if line.upper() == "STATUS JSON":
                    self.status_requests += 1
                    if self.drop_status:
                        return
                    if self.status_delay > 0:
                        time.sleep(self.status_delay)
                super()._handle(line)

        mock = SlowStatusMock()
        with PenWriterSerial(
            port="/dev/mock_slow",
            serial_obj=mock,
            config_path=None,
            sync_config=False,
            auto_connect=True,
        ) as client:
            server = create_web_server(
                client, host="127.0.0.1", port=0, ui_html=b"<html>OK</html>"
            )
            port = server.server_address[1]
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            stderr_buf = io.StringIO()
            try:
                base = f"http://127.0.0.1:{port}"

                # Prime status cache with one healthy poll
                st = json.loads(urllib.request.urlopen(f"{base}/status").read().decode("utf-8"))
                self.assertEqual(st["wifiMode"], "USB")
                self.assertEqual(mock.status_requests, 1)

                # Wait past cache TTL, then make STATUS JSON slow and fire 3 concurrent requests:
                # only 1 new serial STATUS JSON should be sent (others get cached fallback)
                time.sleep(0.25)
                mock.status_delay = 0.35
                results: list[dict] = []

                def _fetch() -> None:
                    data = json.loads(urllib.request.urlopen(f"{base}/status").read().decode("utf-8"))
                    results.append(data)

                threads = [threading.Thread(target=_fetch) for _ in range(3)]
                for th in threads:
                    th.start()
                for th in threads:
                    th.join(timeout=3.0)
                self.assertEqual(len(results), 3)
                self.assertEqual(mock.status_requests, 2)

                # Now simulate STATUS JSON timing out while the HTTP client closes its socket early
                time.sleep(0.25)
                mock.status_delay = 0.0
                mock.drop_status = True
                client.timeout = 0.2

                with redirect_stderr(stderr_buf):
                    # Open raw TCP socket, send GET /status, then immediately close it
                    sock = socket.create_connection(("127.0.0.1", port), timeout=1.0)
                    sock.sendall(b"GET /status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
                    time.sleep(0.05)
                    sock.close()
                    # Wait for the 2.0s server-side status timeout to finish writing to the closed socket
                    time.sleep(2.2)

                self.assertNotIn("BrokenPipeError", stderr_buf.getvalue())
                self.assertNotIn("Traceback", stderr_buf.getvalue())
            finally:
                server.shutdown()
                server.server_close()


if __name__ == "__main__":
    unittest.main()
