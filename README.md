# Writer

Firmware, Python USB-serial host tools, and FreeCAD 3D models for the **PenWriter** 2-DOF coaxial whiteboard drawing arm.

## Structure

- `src/`, `platformio.ini` — PlatformIO firmware supporting:
  - **Makerbase MKS Gen V1.4** (`mks_gen_v1_4`, `ATmega2560`, default) over USB serial with onboard EEPROM settings storage
  - **BIGTREETECH SKR V1.4** (`skr_v1_4`, `LPC1768`) and **SKR V1.4 Turbo** (`skr_v1_4_turbo`, `LPC1769`) over USB CDC serial
  - **ESP32 NodeMCU-32S** (`nodemcu-32s`) with built-in Wi-Fi Web UI and USB serial
- `python/` — Python serial library (`penwriter_serial.py`), CLI/REPL/G-code streamer (`penwriter_cli.py`), and local Web UI bridge (`penwriter_web.py`).
- `docs/WIRING_MKS_GEN_V1_4.md` — Makerbase MKS Gen V1.4 wiring, driver jumpers, USB flashing, and Python usage guide.
- `docs/WIRING_SKR_V1_4.md` — BIGTREETECH SKR V1.4 wiring, driver jumpers, microSD flashing, and Python usage guide.
- `docs/WIRING.md` — ESP32 + DRV8825 breadboard wiring guide and schematic.
- `cad/Writer.FCStd` — Main FreeCAD assembly/design file.
- `cad/3mf/` — Exported `.3mf` printable parts.

## Quick Start (MKS Gen V1.4 + Python)

```bash
# 1. Build and flash MKS Gen V1.4 firmware directly over USB
pio run -e mks_gen_v1_4 -t upload

# 2. Install Python dependency
pip install -r python/requirements.txt

# 3. Launch the local Web UI over USB serial
python3 python/penwriter_cli.py web --open
```

See [docs/WIRING_MKS_GEN_V1_4.md](docs/WIRING_MKS_GEN_V1_4.md) for full pinout, jumper, and CLI details.
