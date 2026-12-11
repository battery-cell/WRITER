# PenWriter on Makerbase MKS Gen V1.4

Complete wiring, flashing, and Python USB-serial setup guide for running **PenWriter** on a **Makerbase MKS Gen V1.4** (`ATmega2560`, RAMPS 1.4-compatible pinout) with standalone Step/Dir drivers (`DRV8825` / `A4988` / `TMC2209` in standalone mode).

---

## 1. MKS Gen V1.4 Pin Mapping

Matches [`src/config.h`](../src/config.h) (`WRITER_BOARD_MKS_GEN_V1_4`).

| PenWriter Function | MKS Gen V1.4 Header / Slot | Arduino Mega / ATmega2560 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **Motor 1 — Shoulder (J1)** | **`X` Driver & `X` Motor** | `STEP=54 (A0/PF0)`, `DIR=55 (A1/PF1)`, `EN=38 (PD7)` | 19T pinion → 60T shoulder gear |
| **Motor 2 — Elbow (J2)** | **`Y` Driver & `Y` Motor** | `STEP=60 (A6/PF6)`, `DIR=61 (A7/PF7)`, `EN=56 (A2/PF2)` | 19T pinion → 48T transfer gear → 60T/90T belt |
| **Shoulder Endstop (J1)** | **`X-` (`X_MIN`)** | `D3` (`PE5`) — wire to **`S`** and **`-` (GND)** | KW10-Z1P microswitch |
| **Elbow Endstop (J2)** | **`Y-` (`Y_MIN`)** | `D14` (`PJ1`) — wire to **`S`** and **`-` (GND)** | KW10-Z1P microswitch |
| **SG90 Pen Servo** | **`SERVOS` → `D11` (`SERVO0`)** | `D11` (`PB5`) — **`S` \| `+5V` \| `GND`** | 50 Hz hardware-timer `Servo` (Timer 5) |
| **Host Serial** | **USB-B Port** | `UART0` via onboard `FT232RL` (`Serial` @ `115200`) | Direct USB upload + Python control |

---

## 2. Driver Jumpers & Hardware Checklist

### Microstepping Jumpers (`MS1`, `MS2`, `MS3` under `X` & `Y` Sockets)
Set the **3 microstepping jumper pairs** underneath the `X` and `Y` driver sockets for **`1/16`** (default firmware setting):

| Driver | `MS1` (`M0`) | `MS2` (`M1`) | `MS3` (`M2`) | Default `Vref` |
| :--- | :---: | :---: | :---: | :--- |
| **DRV8825** (`1/16`) | Open | Open | **ON** | `0.45 V` (`0.9 A`) |
| **DRV8825** (`1/32` optional) | **ON** | **ON** | **ON** | Set `microsteps=32` in Web UI / CLI |
| **A4988** (`1/16`) | **ON** | **ON** | **ON** | `0.45 V` |
| **TMC2209** (standalone `1/16`) | **ON** | **ON** | Open | `0.80–1.00 V` |

> **Important hardware notes:**
> 1. **Driver orientation:** Always align the `EN` / `GND` / `VMOT` silkscreen pins on the driver with the MKS Gen V1.4 socket silkscreen (`DRV8825` trimpot faces the opposite end from `A4988`!). Never plug or unplug motors or drivers while powered.
> 2. **Endstop wiring (`X-` and `Y-`):** Each 3-pin endstop header is labeled **`S`**, **`-` (GND)**, **`+` (+5V)**. Wire each KW10-Z1P switch strictly between **`S`** and **`-` (GND)** — leave **`+`** unconnected so you never short `+5V` to `GND`. Default firmware expects **NC** switches (`ENDSTOP_ACTIVE_LOW = false` in `src/config.h`); set it to `true` for **NO** switches.
> 3. **Servo header (`SERVOS` → `D11`):** Check the board silkscreen beside `D11`: **`S`** = Orange/Yellow signal wire, middle **`+5V`** = Red power wire, **`GND`** = Brown/Black ground wire. MKS Gen V1.4 has an integrated 5V regulator that powers the `SERVOS` `+5V` rail when `12V–24V` is connected.
> 4. **Power input:** Connect **12V–24V DC** to the main **`12V/24V` power terminal** (observe `+` / `-` polarity). USB power alone is enough to flash firmware and talk over serial, but motor power requires the external PSU.
> 5. **Onboard EEPROM:** Unlike SKR V1.4, the ATmega2560 has built-in EEPROM. All runtime settings saved via `CONFIG SET` or the Web UI (speeds, servo pulses, link lengths, microsteps, direction inversion) are stored directly in MKS Gen V1.4 EEPROM and persist across power cycles.

---

## 3. Building & Flashing Firmware (Direct USB)

No microSD card is needed — flash directly over the USB-B cable with PlatformIO:

```bash
# Build firmware (mks_gen_v1_4 is the default environment)
pio run

# Build and upload directly over USB
pio run -e mks_gen_v1_4 -t upload

# Optional: specify the port explicitly
pio run -e mks_gen_v1_4 -t upload --upload-port /dev/ttyUSB0
```

On Linux, the MKS Gen V1.4 FT232RL USB-serial chip enumerates as **`/dev/ttyUSB0`** (`COMx` on Windows, `/dev/cu.usbserial-*` on macOS).

*(Linux tip: if you get a permission error opening `/dev/ttyUSB0`, add your user to the `dialout` group: `sudo usermod -aG dialout $USER` and log out/in.)*

---

## 4. Python Serial Control & Local Web UI

Install the only Python dependency (`pyserial`):

```bash
pip install -r python/requirements.txt
```

### Option A — Local Web UI (Whiteboard Canvas, Sketching, Calibration)
Runs the interactive whiteboard UI on your PC, bridged over USB serial:

```bash
python3 python/penwriter_cli.py web --open
# Or specify the serial port explicitly:
python3 python/penwriter_cli.py --port /dev/ttyUSB0 web --http-port 8080 --open
```

### Option B — Command-Line & Interactive REPL

```bash
# List detected serial ports
python3 python/penwriter_cli.py ports

# Home both joints & check status
python3 python/penwriter_cli.py home
python3 python/penwriter_cli.py status

# Write text on the whiteboard
python3 python/penwriter_cli.py write "HELLO MKS 1.4" --x -120 --y -420 --height 25

# Stream a G-code file (G0/G1/G28/M3/M5)
python3 python/penwriter_cli.py gcode path/to/drawing.gcode

# Open interactive serial console
python3 python/penwriter_cli.py repl
```

### Option C — Use from Your Own Python Scripts

```python
from penwriter_serial import PenWriterSerial

with PenWriterSerial(port="/dev/ttyUSB0", auto_connect=True) as arm:
    arm.home()
    arm.write_text("HELLO!", x=-120, y=-420, height=25)
    arm.draw_paths([
        [(-80, -380), (80, -380), (80, -460), (-80, -460), (-80, -380)],
    ])
    arm.park()
```
