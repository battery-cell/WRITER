# PenWriter on BIGTREETECH SKR V1.4 / V1.4 Turbo

Complete wiring, flashing, and Python USB-serial setup guide for running **PenWriter** on a **BIGTREETECH SKR V1.4** (`LPC1768`) or **SKR V1.4 Turbo** (`LPC1769`) with standalone Step/Dir drivers (`DRV8825` / `A4988` / `TMC2209` in standalone mode).

---

## 1. SKR V1.4 Pin Mapping

Matches [`src/config.h`](../src/config.h) (`WRITER_BOARD_SKR_V1_4`).

| PenWriter Function | SKR V1.4 Header / Slot | LPC176x Pin | Notes |
| :--- | :--- | :--- | :--- |
| **Motor 1 — Shoulder (J1)** | **`X` Driver & `XM` Motor** | `STEP=P2_02`, `DIR=P2_06`, `EN=P2_01` | 19T pinion → 60T shoulder gear |
| **Motor 2 — Elbow (J2)** | **`Y` Driver & `YM` Motor** | `STEP=P0_19`, `DIR=P0_20`, `EN=P2_08` | 19T pinion → 48T transfer gear → 60T/90T belt |
| **Shoulder Endstop (J1)** | **`X-STOP`** | `P1_29` (`S` + `GND`) | KW10-Z1P microswitch (wired between Signal & GND) |
| **Elbow Endstop (J2)** | **`Y-STOP`** | `P1_28` (`S` + `GND`) | KW10-Z1P microswitch (wired between Signal & GND) |
| **SG90 Pen Servo** | **`SERVOS`** | `P2_00` (`GND`, `+5V`, `P2_00`) | 50 Hz hardware PWM (`PWM1.1`) |
| **Host Serial** | **USB-B Port** | Native USB CDC (`UsbSerial`) | Connect directly to PC via USB cable |

---

## 2. Driver Jumpers & Hardware Checklist

### Standalone Step/Dir Microstepping Jumpers (`X` & `Y` Sockets)
Remove the black `UART`/`SPI` jumpers next to the sockets and set the **3 microstepping jumper rows (`MS0`, `MS1`, `MS2`)** underneath the `X` and `Y` driver sockets for **`1/16`** (default firmware setting):

| Driver | `MS0` | `MS1` | `MS2` | Default `Vref` |
| :--- | :---: | :---: | :---: | :--- |
| **DRV8825** (`1/16`) | Open | Open | **ON** | `0.45 V` (`0.9 A`) |
| **DRV8825** (`1/32` optional) | **ON** | **ON** | **ON** | Set `microsteps=32` in Web UI / CLI |
| **A4988** (`1/16`) | **ON** | **ON** | **ON** | `0.45 V` |
| **TMC2209** (standalone `1/16`) | **ON** | **ON** | Open | `0.80–1.00 V` |

> **Important hardware notes:**
> 1. **Driver orientation:** Always align the `EN` / `GND` / `VMOT` silkscreen pins on the driver with the SKR V1.4 socket silkscreen (DRV8825 trimpot faces the opposite end from A4988!).
> 2. **TMC2209 + physical endstops:** On SKR V1.4, the TMC2209 `DIAG` pin is hard-wired to `X-STOP` (`P1_29`) and `Y-STOP` (`P1_28`). If you use TMC2209 drivers with mechanical KW10-Z1P switches, **clip or bend the `DIAG` pin** on both TMC2209 modules (DRV8825 and A4988 do not have a `DIAG` pin).
> 3. **Endstop polarity:** Wire each KW10-Z1P switch between **Signal (`P1_29`/`P1_28`) and `GND`** only — never short `+5V` to `GND`. Default firmware expects **NC** switches (`ENDSTOP_ACTIVE_LOW = false` in `src/config.h`); flip to `true` for **NO** switches.
> 4. **Power & 5V jumper:** Connect **12V–24V DC** to the main `DCIN` terminal and set the onboard **5V power selector jumper** to **`VDD`** (board regulator) when powered from the PSU. For bench USB-only logic tests without motor power, set it to **`USB`**.
> 5. **Servo power:** The SKR V1.4 `SERVOS` header provides `+5V`, `GND`, and `P2_00` (`GND`–`5V`–`SIG`). Double-check the SG90 wire order (Brown=`GND`, Red=`+5V`, Orange=`P2_00`) against the SKR V1.4 silkscreen before plugging in.

---

## 3. Building & Flashing Firmware

Build with PlatformIO:

```bash
# Standard BIGTREETECH SKR V1.4 (LPC1768, 100 MHz — default environment)
pio run -e skr_v1_4

# BIGTREETECH SKR V1.4 Turbo (LPC1769, 120 MHz)
pio run -e skr_v1_4_turbo
```

Flash via microSD card (standard SKR V1.4 bootloader):
1. Copy `.pio/build/skr_v1_4/firmware.bin` (or `skr_v1_4_turbo/firmware.bin`) to the root of a **FAT32** microSD card.
2. Insert the microSD card into the SKR V1.4, connect power/USB, and press **RESET** (or power-cycle).
3. Wait ~5 seconds. The bootloader flashes the firmware and renames `firmware.bin` to **`FIRMWARE.CUR`**, and the board enumerates as a USB serial port (`/dev/ttyACM0` on Linux, `COMx` on Windows, `/dev/cu.usbmodem*` on macOS).

*(Linux tip: if you get a permission error opening `/dev/ttyACM0`, add your user to the `dialout` group: `sudo usermod -aG dialout $USER` and log out/in.)*

---

## 4. Python Serial Control & Local Web UI

Install the only Python dependency (`pyserial`):

```bash
pip install -r python/requirements.txt
```

### Option A — Local Web UI (Whiteboard Canvas, Sketching, Calibration)
Runs the same interactive whiteboard UI from the ESP32 version on your PC, bridged over USB serial:

```bash
python3 python/penwriter_cli.py web --open
# Or specify the serial port explicitly:
python3 python/penwriter_cli.py --port /dev/ttyACM0 web --http-port 8080 --open
```

Settings saved in the Web UI are written to `~/.penwriter_config.json` and automatically re-synced to the SKR V1.4 whenever you reconnect.

### Option B — Command-Line & Interactive REPL

```bash
# List detected serial ports
python3 python/penwriter_cli.py ports

# Home both joints & check status
python3 python/penwriter_cli.py home
python3 python/penwriter_cli.py status

# Write text on the whiteboard
python3 python/penwriter_cli.py write "HELLO SKR 1.4" --x -120 --y -420 --height 25

# Stream a G-code file (G0/G1/G28/M3/M5)
python3 python/penwriter_cli.py gcode path/to/drawing.gcode

# Open interactive serial console
python3 python/penwriter_cli.py repl
```

### Option C — Use from Your Own Python Scripts

```python
from penwriter_serial import PenWriterSerial

with PenWriterSerial(port="/dev/ttyACM0", auto_connect=True) as arm:
    arm.home()
    arm.write_text("HELLO!", x=-120, y=-420, height=25)
    arm.draw_paths([
        [(-80, -380), (80, -380), (80, -460), (-80, -460), (-80, -380)],
    ])
    arm.park()
```
