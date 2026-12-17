"""Python USB-serial client library for PenWriter (MKS Gen V1.4, SKR V1.4 & ESP32).

Handles thread-safe communication with the PenWriter firmware over USB-UART
(MKS Gen V1.4 ATmega2560 / ESP32) or USB CDC (SKR V1.4 / V1.4 Turbo), including:
  - Automatic port discovery via PING/PONG probe (including AVR bootloader boot wait)
  - Live telemetry (STATUS JSON) even while a drawing job is running
  - Immediate STOP abort while busy
  - Chunked polyline upload & automatic batching safe for ATmega2560 and LPC1768 RAM/RX buffers
  - Optional host-side settings backup (~/.penwriter_config.json) with automatic
    re-sync on boards without onboard EEPROM/NVS (SKR V1.4)
"""

from __future__ import annotations

import json
import os
import queue
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import serial
from serial.tools import list_ports


DEFAULT_BAUD = 115200
DEFAULT_CONFIG_PATH = Path.home() / ".penwriter_config.json"
MAX_MKS_PATH_POINTS = 160
MAX_MKS_POLYLINES = 32
MAX_SKR_PATH_POINTS = 400
MAX_SKR_POLYLINES = 64
MAX_ESP32_PATH_POINTS = 1500
MAX_ESP32_POLYLINES = 128
MAX_PTS_LINE_LEN = 56  # Safe for ATmega2560 UART & LPC1768 USB CDC RX ring buffers

CONFIG_KEYS = (
    "penUpUs",
    "penDownUs",
    "penSettleMs",
    "drawSpeed",
    "travelSpeed",
    "autoHome",
    "parkAfter",
    "l1",
    "l2",
    "j1Min",
    "j1Max",
    "j2Min",
    "j2Max",
    "j1Home",
    "j2Home",
    "m1Teeth",
    "m2Teeth",
    "microsteps",
    "m1Inv",
    "m2Inv",
)


class PenWriterError(RuntimeError):
    """Raised on firmware ERR responses, serial I/O errors, or timeouts."""


def list_serial_ports(include_all: bool = False) -> List[Dict[str, Any]]:
    """Return metadata for detected serial ports, sorting likely controller ports first."""
    results: List[Dict[str, Any]] = []
    for p in list_ports.comports():
        desc = p.description or ""
        hwid = p.hwid or ""
        vid = p.vid
        pid = p.pid
        # Skip Linux placeholder /dev/ttyS* entries with no attached hardware
        if not include_all and vid is None and hwid.lower() == "n/a" and desc.lower() == "n/a":
            continue
        # MKS Gen V1.4 uses FT232RL (0x0403) or CH340 (0x1A86); Arduino Mega uses 0x2341;
        # ESP32 typically uses CP210x (0x10C4) or CH340 (0x1A86);
        # SKR V1.4 (LPC176x) CDC uses VID 0x1D50 (OpenMoko) or generic CDC/ACM.
        score = 0
        dev_lower = p.device.lower()
        desc_lower = desc.lower()
        if "acm" in dev_lower or "usbmodem" in dev_lower or "usbserial" in dev_lower or "ttyusb" in dev_lower:
            score += 3
        if vid == 0x1D50 or "marlin" in desc_lower or "smoothie" in desc_lower or "lpc" in desc_lower:
            score += 5
        if vid in (0x0403, 0x1A86, 0x10C4, 0x2341):
            score += 4
        if any(k in desc_lower for k in ("ft232", "ftdi", "ch340", "cp210", "mega", "arduino")):
            score += 2
        if "usb" in dev_lower and score == 0:
            score += 2
        results.append(
            {
                "device": p.device,
                "description": desc,
                "hwid": hwid,
                "vid": vid,
                "pid": pid,
                "score": score,
            }
        )
    results.sort(key=lambda item: (-item["score"], item["device"]))
    return results


def auto_detect_port(baudrate: int = DEFAULT_BAUD, timeout: float = 1.0) -> str:
    """Probe candidate serial ports with PING and return the first PenWriter port."""
    candidates = list_serial_ports()
    if not candidates:
        raise PenWriterError("No serial ports found. Plug in the controller USB cable.")

    errors: List[str] = []
    for cand in candidates:
        dev = cand["device"]
        try:
            with PenWriterSerial(
                port=dev,
                baudrate=baudrate,
                timeout=timeout,
                sync_config=False,
                auto_connect=True,
            ) as client:
                if client.ping(timeout=timeout):
                    return dev
        except Exception as exc:
            errors.append(f"{dev}: {exc}")

    detail = "; ".join(errors) if errors else "no port responded to PING"
    raise PenWriterError(f"Could not auto-detect PenWriter board ({detail}).")


def escape_serial_text(text: str) -> str:
    """Escape backslashes and newlines so multi-line text fits on one serial line."""
    return (
        text.replace("\\", "\\\\")
        .replace("\r\n", "\n")
        .replace("\r", "")
        .replace("\n", "\\n")
        .replace("\t", "\\t")
    )


def parse_paths_string(raw: str) -> List[List[Tuple[float, float]]]:
    """Parse Web UI path string 'x1,y1;x2,y2|x3,y3;x4,y4' into polylines."""
    paths: List[List[Tuple[float, float]]] = []
    for poly_str in raw.split("|"):
        poly: List[Tuple[float, float]] = []
        for pt_str in poly_str.split(";"):
            pt_str = pt_str.strip()
            if not pt_str:
                continue
            parts = pt_str.split(",")
            if len(parts) != 2:
                raise ValueError(f"Invalid point '{pt_str}'")
            x = float(parts[0].strip())
            y = float(parts[1].strip())
            poly.append((x, y))
        if poly:
            paths.append(poly)
    if not paths:
        raise ValueError("No valid points provided")
    return paths


class PenWriterSerial:
    """Thread-safe serial client for PenWriter firmware."""

    def __init__(
        self,
        port: Optional[str] = None,
        baudrate: int = DEFAULT_BAUD,
        timeout: float = 2.0,
        config_path: Optional[Path] = DEFAULT_CONFIG_PATH,
        sync_config: bool = True,
        on_line: Optional[Callable[[str], None]] = None,
        serial_obj: Optional[Any] = None,
        auto_connect: bool = False,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.config_path = Path(config_path) if config_path is not None else None
        self.sync_config = sync_config
        self.on_line = on_line
        self.board_name: str = "UNKNOWN"

        self._ser: Optional[Any] = serial_obj
        self._owns_serial = serial_obj is None
        self._running = False
        self._reader_thread: Optional[threading.Thread] = None

        self._cmd_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._awaiting_mode: Optional[str] = None
        self._reply_queue: "queue.Queue[str]" = queue.Queue()

        self._job_done_event = threading.Event()
        self._job_done_event.set()
        self._ready_event = threading.Event()
        self._last_job_result: Tuple[bool, str] = (True, "Ready")
        self._connected_error: Optional[str] = None

        if auto_connect:
            self.connect()

    def __enter__(self) -> "PenWriterSerial":
        if not self.is_connected:
            self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    @property
    def is_connected(self) -> bool:
        return self._running and self._ser is not None

    def connect(self) -> None:
        if self._running:
            return

        opened_fresh = False
        if self._ser is None:
            if not self.port:
                self.port = auto_detect_port(baudrate=self.baudrate)
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baudrate
            ser.timeout = 0.1
            ser.write_timeout = 2.0
            # Critical for LPC1768 USB CDC: CDC_DTE_PRESENT sets UsbSerial.host_connected = true
            ser.dtr = True
            ser.rts = False
            ser.open()
            ser.dtr = True
            self._ser = ser
            self._owns_serial = True
            opened_fresh = True
            try:
                ser.reset_input_buffer()
            except Exception:
                pass

        self._connected_error = None
        self._ready_event.clear()
        self._running = True
        self._reader_thread = threading.Thread(
            target=self._reader_loop, name="penwriter-serial-rx", daemon=True
        )
        self._reader_thread.start()

        # On boards with DTR auto-reset (ATmega2560 / MKS Gen V1.4, ESP32),
        # opening the port drops the MCU into its bootloader. Transmitting
        # bytes (e.g. PING) during that window keeps the STK500v2 bootloader
        # alive indefinitely, so stay silent until the firmware boot banner
        # arrives or the bootloader timeout window has elapsed.
        if opened_fresh:
            self._ready_event.wait(timeout=2.0)

        # Verify communication with PING (keep a quiet gap between retries so
        # a slow bootloader always gets an uninterrupted window to exit).
        deadline = time.monotonic() + max(self.timeout, 4.0)
        pong = False
        while time.monotonic() < deadline:
            if self.ping(timeout=0.5):
                pong = True
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if not self._ready_event.is_set():
                self._ready_event.wait(timeout=min(1.5, remaining))
            else:
                time.sleep(min(0.2, remaining))
        if not pong:
            self.close()
            raise PenWriterError(f"No response to PING on {self.port}")

        try:
            self.board_name = self.get_board()
        except Exception:
            self.board_name = "UNKNOWN"

        # Restore persisted settings to boards without onboard EEPROM/NVS (SKR V1.4).
        # MKS Gen V1.4 (ATmega2560 EEPROM) and ESP32 (NVS) persist settings on-board.
        if (
            self.sync_config
            and self.config_path is not None
            and self.config_path.exists()
            and "SKR" in self.board_name.upper()
        ):
            try:
                saved = json.loads(self.config_path.read_text(encoding="utf-8"))
                if isinstance(saved, dict) and saved:
                    self.set_config(saved, persist=False)
            except Exception:
                pass

    def close(self) -> None:
        self._running = False
        if self._reader_thread is not None and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.5)
        self._reader_thread = None
        if self._ser is not None and self._owns_serial:
            try:
                self._ser.close()
            except Exception:
                pass
        if self._owns_serial:
            self._ser = None

    def _reader_loop(self) -> None:
        pending = bytearray()
        while self._running and self._ser is not None:
            try:
                raw = self._ser.readline()
            except Exception as exc:
                self._connected_error = str(exc)
                self._running = False
                self._reply_queue.put(f"__SERIAL_ERROR__:{exc}")
                self._job_done_event.set()
                break

            if not raw:
                continue

            if isinstance(raw, str):
                chunk = raw.encode("utf-8", errors="replace")
            else:
                chunk = bytes(raw)

            pending.extend(chunk)
            # Reassemble lines split across pyserial's 100 ms read timeout
            if not pending.endswith(b"\n") and not pending.endswith(b"\r"):
                if len(pending) < 4096:
                    continue

            raw_line = bytes(pending)
            pending.clear()

            line = raw_line.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            if self.on_line is not None:
                try:
                    self.on_line(line)
                except Exception:
                    pass

            self._dispatch_line(line)

    def _dispatch_line(self, line: str) -> None:
        if line.startswith("PenWriter ready"):
            self._ready_event.set()

        with self._state_lock:
            mode = self._awaiting_mode

        if mode == "ping" and line == "PONG":
            self._reply_queue.put(line)
            return
        if mode == "board" and line.startswith("BOARD="):
            self._reply_queue.put(line)
            return
        if mode == "json" and line.startswith("JSON:"):
            self._reply_queue.put(line)
            return
        if mode == "status_json" and line.startswith("JSON:") and '"busy"' in line:
            self._reply_queue.put(line)
            return
        if mode == "config_json" and line.startswith("JSON:") and '"penUpUs"' in line:
            self._reply_queue.put(line)
            return
        if mode == "line":
            self._reply_queue.put(line)
            return
        if mode == "ack" and (
            line.startswith("OK")
            or line.startswith("ERR:")
            or line.startswith("QUEUED:")
        ):
            self._reply_queue.put(line)
            return
        if mode == "job_start" and (
            line.startswith("QUEUED:")
            or line.startswith("ERR:")
            or line.startswith("OK")
        ):
            self._reply_queue.put(line)
            return

        # Asynchronous job completion message arriving when no immediate ack is awaited
        if line.startswith("OK:"):
            with self._state_lock:
                self._last_job_result = (True, line[3:].strip())
            self._job_done_event.set()
        elif line.startswith("ERR:"):
            with self._state_lock:
                self._last_job_result = (False, line[4:].strip())
            self._job_done_event.set()

    def _drain_reply_queue(self) -> None:
        while True:
            try:
                self._reply_queue.get_nowait()
            except queue.Empty:
                break

    def _send_and_expect(
        self, command: str, mode: str, timeout: Optional[float] = None
    ) -> str:
        wait_s = self.timeout if timeout is None else timeout
        with self._cmd_lock:
            if not self.is_connected or self._ser is None:
                raise PenWriterError(
                    f"Serial port not connected ({self._connected_error or 'closed'})"
                )
            self._drain_reply_queue()
            with self._state_lock:
                self._awaiting_mode = mode
            try:
                payload = (command.rstrip("\r\n") + "\n").encode("utf-8")
                self._ser.write(payload)
                if hasattr(self._ser, "flush"):
                    self._ser.flush()
                reply = self._reply_queue.get(timeout=wait_s)
            except queue.Empty:
                raise PenWriterError(f"Timeout waiting for reply to '{command}'")
            except (serial.SerialException, OSError) as exc:
                self._connected_error = str(exc)
                raise PenWriterError(f"Serial error on '{command}': {exc}") from exc
            finally:
                with self._state_lock:
                    self._awaiting_mode = None

        if reply.startswith("__SERIAL_ERROR__:"):
            raise PenWriterError(f"Serial error: {reply.split(':', 1)[1]}")
        return reply

    def _send_job(
        self, command: str, wait: bool = True, job_timeout: float = 300.0
    ) -> str:
        self._job_done_event.clear()
        reply = self._send_and_expect(command, mode="job_start")
        if reply.startswith("ERR:"):
            self._job_done_event.set()
            raise PenWriterError(reply[4:].strip())

        # Older ESP32 firmware without QUEUED: may directly return OK:/ERR: when done
        if reply.startswith("OK"):
            self._job_done_event.set()
            return reply[3:].strip() if reply.startswith("OK:") else "OK"

        label = reply[7:].strip() if reply.startswith("QUEUED:") else reply
        if not wait:
            return label

        return self.wait_for_idle(timeout=job_timeout)

    def wait_for_idle(self, timeout: float = 300.0) -> str:
        """Block until the active firmware job finishes, raising PenWriterError on failure."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            remaining = max(0.05, min(0.5, deadline - time.monotonic()))
            if self._job_done_event.wait(timeout=remaining):
                with self._state_lock:
                    ok, msg = self._last_job_result
                if not ok:
                    raise PenWriterError(msg)
                return msg
            # Fallback check in case completion line was missed
            try:
                st = self.status(timeout=1.0)
                if not st.get("busy", 0):
                    return str(st.get("msg", "Done"))
            except PenWriterError:
                pass
        raise PenWriterError("Timeout waiting for motion job to complete")

    # ================= IMMEDIATE / QUERY COMMANDS =================

    def ping(self, timeout: float = 0.8) -> bool:
        try:
            return self._send_and_expect("PING", mode="ping", timeout=timeout) == "PONG"
        except PenWriterError:
            return False

    def get_board(self) -> str:
        reply = self._send_and_expect("BOARD", mode="board")
        return reply.split("=", 1)[1].strip() if "=" in reply else reply

    def status(self, timeout: Optional[float] = None) -> Dict[str, Any]:
        reply = self._send_and_expect("STATUS JSON", mode="status_json", timeout=timeout)
        try:
            return json.loads(reply[5:])
        except json.JSONDecodeError as exc:
            raise PenWriterError(f"Malformed JSON status reply: {exc}") from exc

    def get_config(self) -> Dict[str, Any]:
        reply = self._send_and_expect("CONFIG JSON", mode="config_json")
        try:
            return json.loads(reply[5:])
        except json.JSONDecodeError as exc:
            raise PenWriterError(f"Malformed JSON config reply: {exc}") from exc

    def set_config(self, values: Dict[str, Any], persist: bool = True) -> str:
        tokens: List[str] = []
        clean: Dict[str, Any] = {}
        for k in CONFIG_KEYS:
            if k not in values:
                continue
            v = values[k]
            if isinstance(v, bool):
                v_str = "1" if v else "0"
                clean[k] = 1 if v else 0
            else:
                v_str = str(v)
                clean[k] = v
            tokens.append(f"{k}={v_str}")

        if not tokens:
            raise PenWriterError("No valid config parameters supplied")

        # Chunk CONFIG SET lines to stay well inside the 128-byte USB CDC RX buffer
        chunk: List[str] = []
        chunk_len = len("CONFIG SET")
        for tok in tokens:
            if chunk and chunk_len + 1 + len(tok) > 96:
                self._send_config_chunk(chunk)
                chunk = []
                chunk_len = len("CONFIG SET")
            chunk.append(tok)
            chunk_len += 1 + len(tok)
        if chunk:
            self._send_config_chunk(chunk)

        if persist and self.config_path is not None:
            try:
                latest = self.get_config()
                self.config_path.write_text(
                    json.dumps(latest, indent=2) + "\n", encoding="utf-8"
                )
            except Exception:
                pass

        return "Settings saved"

    def _send_config_chunk(self, tokens: Sequence[str]) -> None:
        reply = self._send_and_expect("CONFIG SET " + " ".join(tokens), mode="ack")
        if reply.startswith("ERR:"):
            raise PenWriterError(reply[4:].strip())

    def stop(self) -> str:
        reply = self._send_and_expect("STOP", mode="ack")
        self._job_done_event.set()
        if reply.startswith("ERR:"):
            raise PenWriterError(reply[4:].strip())
        return reply[3:].strip() if reply.startswith("OK:") else reply

    def set_motors(self, enabled: bool) -> str:
        cmd = "ENABLE" if enabled else "DISABLE"
        reply = self._send_and_expect(cmd, mode="ack")
        if reply.startswith("ERR:"):
            raise PenWriterError(reply[4:].strip())
        return reply[3:].strip() if reply.startswith("OK:") else reply

    def zero(self, j1: float = -90.0, j2: float = 0.0) -> str:
        reply = self._send_and_expect(f"ZERO {j1:.3f} {j2:.3f}", mode="ack")
        if reply.startswith("ERR:"):
            raise PenWriterError(reply[4:].strip())
        return reply[3:].strip() if reply.startswith("OK:") else reply

    def pen_test(self, pulse_us: int) -> str:
        reply = self._send_and_expect(f"PENTEST {int(pulse_us)}", mode="ack")
        if reply.startswith("ERR:"):
            raise PenWriterError(reply[4:].strip())
        return reply[3:].strip() if reply.startswith("OK:") else reply

    def raw_command(self, line: str, timeout: Optional[float] = None) -> str:
        return self._send_and_expect(line, mode="line", timeout=timeout)

    # ================= MOTION & DRAWING COMMANDS =================

    def home(self, axis: Optional[str] = None, wait: bool = True) -> str:
        if axis:
            axis_u = axis.strip().upper()
            if axis_u not in ("J1", "J2"):
                raise PenWriterError("axis must be 'j1', 'j2', or None")
            return self._send_job(f"HOME {axis_u}", wait=wait)
        return self._send_job("HOME", wait=wait)

    def park(self, wait: bool = True) -> str:
        return self._send_job("PARK", wait=wait)

    def set_pen(self, down: bool, wait: bool = True) -> str:
        return self._send_job("PEN DOWN" if down else "PEN UP", wait=wait)

    def pen_up(self, wait: bool = True) -> str:
        return self.set_pen(False, wait=wait)

    def pen_down(self, wait: bool = True) -> str:
        return self.set_pen(True, wait=wait)

    def move(self, x: float, y: float, wait: bool = True) -> str:
        return self._send_job(f"MOVE {x:.3f} {y:.3f}", wait=wait)

    def line(self, x: float, y: float, wait: bool = True) -> str:
        return self._send_job(f"LINE {x:.3f} {y:.3f}", wait=wait)

    def jog(self, dx: float, dy: float, wait: bool = True) -> str:
        return self._send_job(f"JOG {dx:.3f} {dy:.3f}", wait=wait)

    def joints(self, j1: float, j2: float, wait: bool = True) -> str:
        return self._send_job(f"JOINTS {j1:.3f} {j2:.3f}", wait=wait)

    def write_text(
        self,
        text: str,
        x: float = -120.0,
        y: float = -420.0,
        height: float = 25.0,
        angle: float = 0.0,
        auto_home: Optional[bool] = None,
        park_after: Optional[bool] = None,
        wait: bool = True,
    ) -> str:
        cleaned = text.strip()
        if not cleaned:
            raise PenWriterError("Text is empty")
        if auto_home is None or park_after is None:
            cfg = self.get_config()
            if auto_home is None:
                auto_home = bool(cfg.get("autoHome", 1))
            if park_after is None:
                park_after = bool(cfg.get("parkAfter", 0))
        esc = escape_serial_text(cleaned)
        cmd = (
            f"WRITEEX {x:.2f} {y:.2f} {height:.2f} {angle:.2f} "
            f"{1 if auto_home else 0} {1 if park_after else 0} {esc}"
        )
        return self._send_job(cmd, wait=wait)

    def _path_limits(self) -> Tuple[int, int]:
        board_u = self.board_name.upper()
        if any(k in board_u for k in ("MKS", "ATMEGA", "AVR")):
            return MAX_MKS_PATH_POINTS, MAX_MKS_POLYLINES
        if any(k in board_u for k in ("SKR", "LPC")):
            return MAX_SKR_PATH_POINTS, MAX_SKR_POLYLINES
        return MAX_ESP32_PATH_POINTS, MAX_ESP32_POLYLINES

    def draw_paths(
        self,
        paths: Sequence[Sequence[Tuple[float, float]]],
        auto_home: Optional[bool] = None,
        park_after: Optional[bool] = None,
        wait: bool = True,
    ) -> str:
        non_empty = [[(float(x), float(y)) for (x, y) in poly] for poly in paths if poly]
        if not non_empty:
            raise PenWriterError("No paths provided")

        if auto_home is None or park_after is None:
            cfg = self.get_config()
            if auto_home is None:
                auto_home = bool(cfg.get("autoHome", 1))
            if park_after is None:
                park_after = bool(cfg.get("parkAfter", 0))

        total_pts = sum(len(poly) for poly in non_empty)
        max_pts, max_polys = self._path_limits()

        if total_pts <= max_pts and len(non_empty) <= max_polys:
            return self._upload_and_run_paths(non_empty, bool(auto_home), bool(park_after), wait=wait)

        # Large sketch exceeding single-buffer point or polyline limit: split into sequential batches
        batches: List[List[List[Tuple[float, float]]]] = []
        current_batch: List[List[Tuple[float, float]]] = []
        current_pts = 0
        for poly in non_empty:
            if len(poly) > max_pts:
                # Subdivide an extra-long single polyline with shared boundary point
                idx = 0
                while idx < len(poly):
                    if current_batch:
                        batches.append(current_batch)
                        current_batch = []
                        current_pts = 0
                    end = min(len(poly), idx + max_pts)
                    batches.append([poly[idx:end]])
                    if end >= len(poly):
                        break
                    idx = end - 1
            else:
                if (
                    current_batch
                    and (current_pts + len(poly) > max_pts or len(current_batch) >= max_polys)
                ):
                    batches.append(current_batch)
                    current_batch = []
                    current_pts = 0
                current_batch.append(poly)
                current_pts += len(poly)
        if current_batch:
            batches.append(current_batch)

        if not wait:
            # Run batches asynchronously in a helper thread so HTTP /draw returns immediately
            def _run_batches() -> None:
                for i, batch in enumerate(batches):
                    self._upload_and_run_paths(
                        batch,
                        auto_home=(bool(auto_home) and i == 0),
                        park_after=(bool(park_after) and i == len(batches) - 1),
                        wait=True,
                    )

            threading.Thread(target=_run_batches, daemon=True).start()
            return f"Drawing sketch ({len(batches)} batches)"

        last = "Sketch complete"
        for i, batch in enumerate(batches):
            last = self._upload_and_run_paths(
                batch,
                auto_home=(bool(auto_home) and i == 0),
                park_after=(bool(park_after) and i == len(batches) - 1),
                wait=True,
            )
        return last

    def _upload_and_run_paths(
        self,
        paths: Sequence[Sequence[Tuple[float, float]]],
        auto_home: bool,
        park_after: bool,
        wait: bool,
    ) -> str:
        reply = self._send_and_expect("PATH BEGIN", mode="ack")
        if reply.startswith("ERR:"):
            raise PenWriterError(reply[4:].strip())

        for poly in paths:
            r_poly = self._send_and_expect("PATH POLY", mode="ack")
            if r_poly.startswith("ERR:"):
                raise PenWriterError(r_poly[4:].strip())

            chunk_pts: List[str] = []
            chunk_len = len("PATH PTS ")
            for x, y in poly:
                pt_str = f"{x:.2f},{y:.2f}"
                if chunk_pts and chunk_len + 1 + len(pt_str) > MAX_PTS_LINE_LEN:
                    r_pts = self._send_and_expect("PATH PTS " + ";".join(chunk_pts), mode="ack")
                    if r_pts.startswith("ERR:"):
                        raise PenWriterError(r_pts[4:].strip())
                    chunk_pts = []
                    chunk_len = len("PATH PTS ")
                chunk_pts.append(pt_str)
                chunk_len += len(pt_str) + 1
            if chunk_pts:
                r_pts = self._send_and_expect("PATH PTS " + ";".join(chunk_pts), mode="ack")
                if r_pts.startswith("ERR:"):
                    raise PenWriterError(r_pts[4:].strip())

        return self._send_job(
            f"PATH RUN {1 if auto_home else 0} {1 if park_after else 0}", wait=wait
        )

    def stream_gcode(
        self,
        lines: Iterable[str],
        on_progress: Optional[Callable[[int, str], None]] = None,
    ) -> int:
        """Stream supported G-code lines (G0/G1/G28/M3/M5/M17/M18/M84) synchronously."""
        executed = 0
        for raw_line in lines:
            # Strip ';' and '(...)' G-code comments
            line = raw_line.split(";", 1)[0]
            while "(" in line and ")" in line:
                start = line.index("(")
                end = line.index(")", start)
                line = line[:start] + line[end + 1 :]
            line = line.strip()
            if not line:
                continue
            head = line.split()[0].upper()
            if head in ("G0", "G00", "G1", "G01", "G28", "M3", "M5"):
                self._send_job(line, wait=True)
            elif head in ("M17", "M18", "M84"):
                r = self._send_and_expect(line, mode="ack")
                if r.startswith("ERR:"):
                    raise PenWriterError(r[4:].strip())
            else:
                continue
            executed += 1
            if on_progress is not None:
                on_progress(executed, line)
        return executed
