#!/usr/bin/env python3
"""Command-line tool, interactive REPL, G-code sender, and Web UI launcher for PenWriter.

Examples:
    python3 python/penwriter_cli.py ports
    python3 python/penwriter_cli.py web --open
    python3 python/penwriter_cli.py --port /dev/ttyUSB0 home
    python3 python/penwriter_cli.py write "HELLO MKS!" --x -120 --y -420 --height 25
    python3 python/penwriter_cli.py repl
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Optional

from penwriter_serial import (
    DEFAULT_BAUD,
    DEFAULT_CONFIG_PATH,
    PenWriterError,
    PenWriterSerial,
    list_serial_ports,
)
from penwriter_web import serve_web_ui


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="PenWriter Python USB-Serial Controller (MKS Gen V1.4, SKR V1.4 & ESP32)"
    )
    parser.add_argument(
        "-p",
        "--port",
        default=None,
        help="Serial port (e.g. /dev/ttyUSB0, /dev/ttyACM0, or COM5). Auto-detected if omitted.",
    )
    parser.add_argument(
        "-b",
        "--baud",
        type=int,
        default=DEFAULT_BAUD,
        help=f"Baud rate (default: {DEFAULT_BAUD})",
    )
    parser.add_argument(
        "--config-file",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help=f"Local JSON file for host-side settings backup (default: {DEFAULT_CONFIG_PATH})",
    )
    parser.add_argument(
        "--no-sync-config",
        action="store_true",
        help="Do not push saved local settings to boards without onboard EEPROM on connect",
    )

    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ports", help="List available serial ports")

    p_web = sub.add_parser("web", help="Launch local Web UI bridge in your browser")
    p_web.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    p_web.add_argument("--http-port", type=int, default=8080, help="HTTP port (default: 8080)")
    p_web.add_argument("--open", action="store_true", help="Automatically open browser")

    sub.add_parser("repl", help="Interactive serial console")

    p_status = sub.add_parser("status", help="Show live arm position and state")
    p_status.add_argument("--json", action="store_true", help="Print raw JSON")

    p_cfg = sub.add_parser("config", help="Show or update runtime settings")
    p_cfg.add_argument("pairs", nargs="*", help="Optional key=value updates (e.g. drawSpeed=50)")

    p_home = sub.add_parser("home", help="Home J1 & J2 (or one axis) using endstops")
    p_home.add_argument("--axis", choices=["j1", "j2"], default=None)

    sub.add_parser("park", help="Lift pen and move arm to park pose")
    sub.add_parser("enable", help="Enable stepper drivers")
    sub.add_parser("disable", help="Disable stepper drivers")
    sub.add_parser("stop", help="Emergency stop current motion and lift pen")

    p_zero = sub.add_parser("zero", help="Manually set current pose angles")
    p_zero.add_argument("j1", type=float, nargs="?", default=-90.0)
    p_zero.add_argument("j2", type=float, nargs="?", default=0.0)

    p_pen = sub.add_parser("pen", help="Raise/lower pen or test raw servo pulse")
    p_pen.add_argument("state", help="up, down, or pulse width in microseconds (500..2500)")

    p_move = sub.add_parser("move", help="Pen up + rapid move to (x, y) mm")
    p_move.add_argument("x", type=float)
    p_move.add_argument("y", type=float)

    p_line = sub.add_parser("line", help="Pen down + straight line to (x, y) mm")
    p_line.add_argument("x", type=float)
    p_line.add_argument("y", type=float)

    p_joints = sub.add_parser("joints", help="Move directly to (j1, j2) degrees")
    p_joints.add_argument("j1", type=float)
    p_joints.add_argument("j2", type=float)

    p_write = sub.add_parser("write", help="Write text on the whiteboard")
    p_write.add_argument("text", help="Text to write (supports \\n for multiple lines)")
    p_write.add_argument("--x", type=float, default=-120.0)
    p_write.add_argument("--y", type=float, default=-420.0)
    p_write.add_argument("--height", type=float, default=25.0)
    p_write.add_argument("--angle", type=float, default=0.0)
    p_write.add_argument("--no-auto-home", action="store_true")
    p_write.add_argument("--park", action="store_true")

    p_gcode = sub.add_parser("gcode", help="Stream a G-code file to the arm")
    p_gcode.add_argument("file", type=Path, help="Path to .gcode file")

    p_raw = sub.add_parser("raw", help="Send a raw firmware command")
    p_raw.add_argument("line", nargs="+")

    return parser


def run_repl(client: PenWriterSerial) -> None:
    print(f"Connected to {client.board_name} on {client.port} @ {client.baudrate} baud.")
    print("Type firmware commands (HELP, STATUS, HOME, MOVE 0 -420, STOP) or 'quit' to exit.")
    client.on_line = lambda ln: print(f"  < {ln}")
    try:
        while True:
            try:
                line = input("penwriter> ").strip()
            except EOFError:
                print()
                break
            if not line:
                continue
            if line.lower() in ("quit", "exit", "q"):
                break
            if client._ser is not None:
                client._ser.write((line + "\n").encode("utf-8"))
                if hasattr(client._ser, "flush"):
                    client._ser.flush()
    except KeyboardInterrupt:
        print()
    finally:
        client.on_line = None


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "ports":
        ports = list_serial_ports()
        if not ports:
            print("No serial ports detected.")
            return 0
        for p in ports:
            tag = " [likely controller]" if p["score"] >= 3 else ""
            print(f"{p['device']:20s}  {p['description']}{tag}  ({p['hwid']})")
        return 0

    try:
        with PenWriterSerial(
            port=args.port,
            baudrate=args.baud,
            config_path=args.config_file,
            sync_config=not args.no_sync_config,
            auto_connect=True,
        ) as client:
            if args.command == "web":
                serve_web_ui(
                    client,
                    host=args.host,
                    port=args.http_port,
                    open_browser=args.open,
                )
            elif args.command == "repl":
                run_repl(client)
            elif args.command == "status":
                st = client.status()
                if args.json:
                    print(json.dumps(st, indent=2))
                else:
                    print(
                        f"Board: {st.get('board')} | "
                        f"XY=({st['x']:.2f}, {st['y']:.2f}) mm | "
                        f"J1={st['j1']:.2f}° J2={st['j2']:.2f}° | "
                        f"Pen={'DOWN' if st['pen'] else 'UP'} | "
                        f"Motors={'ON' if st['enabled'] else 'OFF'} | "
                        f"Homed={st['homed']} | SW=({st['sw1']},{st['sw2']}) | "
                        f"{'BUSY' if st['busy'] else 'IDLE'} | {st['msg']}"
                    )
            elif args.command == "config":
                if args.pairs:
                    updates = {}
                    for pair in args.pairs:
                        if "=" not in pair:
                            raise PenWriterError(f"Expected key=value, got '{pair}'")
                        k, v = pair.split("=", 1)
                        updates[k] = v
                    print(client.set_config(updates, persist=True))
                print(json.dumps(client.get_config(), indent=2))
            elif args.command == "home":
                print(client.home(axis=args.axis, wait=True))
            elif args.command == "park":
                print(client.park(wait=True))
            elif args.command == "enable":
                print(client.set_motors(True))
            elif args.command == "disable":
                print(client.set_motors(False))
            elif args.command == "stop":
                print(client.stop())
            elif args.command == "zero":
                print(client.zero(args.j1, args.j2))
            elif args.command == "pen":
                s = args.state.lower()
                if s == "up":
                    print(client.pen_up(wait=True))
                elif s == "down":
                    print(client.pen_down(wait=True))
                else:
                    print(client.pen_test(int(s)))
            elif args.command == "move":
                print(client.move(args.x, args.y, wait=True))
            elif args.command == "line":
                print(client.line(args.x, args.y, wait=True))
            elif args.command == "joints":
                print(client.joints(args.j1, args.j2, wait=True))
            elif args.command == "write":
                msg = client.write_text(
                    args.text,
                    x=args.x,
                    y=args.y,
                    height=args.height,
                    angle=args.angle,
                    auto_home=False if args.no_auto_home else None,
                    park_after=True if args.park else None,
                    wait=True,
                )
                print(msg)
            elif args.command == "gcode":
                lines = args.file.read_text(encoding="utf-8").splitlines()
                count = client.stream_gcode(
                    lines,
                    on_progress=lambda n, cmd: print(f"[{n}] {cmd}"),
                )
                print(f"Finished streaming {count} G-code commands.")
            elif args.command == "raw":
                print(client.raw_command(" ".join(args.line)))
    except PenWriterError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
