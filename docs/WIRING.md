# PenWriter Wiring Pinout & Schematic (DRV8825)

![PenWriter Wiring Schematic](wiring_schematic.svg)

Open [wiring_schematic.svg](wiring_schematic.svg) in any browser or SVG viewer for the full color-coded diagram.

---

## 1. ESP32-DEV (30-Pin) ↔ Dual DRV8825 Stepper Drivers

Matches [src/config.h](../src/config.h).

| ESP32-DEV Pin | Board Label | Driver 1 — Shoulder (M1) | Driver 2 — Elbow (M2) |
| :--- | :--- | :--- | :--- |
| **GPIO 19** | `D19` *(right)* | `STEP` | — |
| **GPIO 21** | `D21` *(right)* | `DIR` | — |
| **GPIO 22** | `D22` *(right)* | — | `STEP` |
| **GPIO 23** | `D23` *(right)* | — | `DIR` |
| **GPIO 13** | `D13` *(left)* | `EN` *(shared, active LOW)* | `EN` *(shared, active LOW)* |
| **3.3V** | `3V3` *(right)* | `M2`, `RST`, `SLP` *(leave `M0`, `M1` open for 1/16)* | `M2`, `RST`, `SLP` *(leave `M0`, `M1` open for 1/16)* |
| **GND** | `GND` | Both `GND` pins *(tied to PSU `−`)* | Both `GND` pins *(tied to PSU `−`)* |
| *(Leave open)* | — | `FAULT` *(do **NOT** wire to `3V3`!)* | `FAULT` *(do **NOT** wire to `3V3`!)* |

### Motor Power & Coils (Both DRV8825 Drivers)
- **`VMOT`:** `12V–24V DC` power supply `+` (DRV8825 supports `8.2V–45V`) with a **100 µF (≥35V)** electrolytic capacitor right across `VMOT` & `GND` on each driver.
- **`GND` (top-right & bottom-right):** Connect **both** `GND` pins and tie them to `PSU (−)` and `ESP32 GND`.
- **`FAULT` (second pin from bottom-right):** **Leave completely unconnected!** Unlike A4988, DRV8825 has an internal 3.3V logic regulator powered from `VMOT` and has no `VDD` pin.
- **`A1` / `A2`:** NEMA 17 Coil A pair (~1–5 Ω continuity).
- **`B1` / `B2`:** NEMA 17 Coil B pair (~1–5 Ω continuity).

---

## 2. DRV8825 Microstepping Jumpers

DRV8825 has internal 100 kΩ pull-downs on `M0`, `M1`, `M2`, so unconnected pins read LOW:

| Microstepping | `M0` | `M1` | `M2` | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `1/1` (Full) | Open | Open | Open | Loudest, coarsest |
| `1/2` | `3V3` | Open | Open | |
| `1/4` | Open | `3V3` | Open | |
| `1/8` | `3V3` | `3V3` | Open | |
| **`1/16` *(default)*** | **Open** | **Open** | **`3V3`** | Matches firmware default (`MICROSTEPS = 16`) |
| **`1/32` *(optional)*** | **`3V3`** | **`3V3`** | **`3V3`** | Set **Microsteps = 32** in Web UI Settings (smoother/quieter) |

> **Watch out if upgrading from A4988:** If you left all three microstep jumpers (`M0`, `M1`, `M2`) tied to `3V3` from an A4988 setup, DRV8825 will run at **1/32** instead of 1/16 — either disconnect `M0` & `M1`, or simply switch **Microsteps → 32** in the Web UI Settings!

---

## 3. Peripherals

| ESP32-DEV Pin | Board Label | Peripheral |
| :--- | :--- | :--- |
| **GPIO 18** | `D18` *(right)* | **SG90 Pen Servo** Signal *(Orange; power Red from external **5V** + shared GND)* |
| **GPIO 16** | `RX2` *(right)* | **Shoulder Endstop (KW10-Z1P)** → other leg to `GND` |
| **GPIO 17** | `TX2` *(right)* | **Elbow Endstop (KW10-Z1P)** → other leg to `GND` |

---

## 4. `Vref` Setup & Driver Comparison

| Driver | `1/16` Jumpers | Logic Power (`3V3`) | Starting `Vref` |
| :--- | :--- | :--- | :--- |
| **DRV8825** *(current)* | `M2` → `3V3` (`M0`, `M1` open) | `RST`, `SLP` → `3V3` *(leave `FAULT` open!)* | **`0.45 V`** (`I_max = Vref × 2` → `0.9 A`) |
| **A4988** | `MS1`, `MS2`, `MS3` → `3V3` | `VDD`, `RST`, `SLP` → `3V3` | **`0.45 V`** *(safe start; `R100` → `0.65 V`, `R050` → `0.35 V`)* |
| **TMC2209** | `MS1`, `MS2` → `3V3` | `VIO` → `3V3` | **`0.80–1.00 V`** |

### Setting `Vref` Safely on DRV8825
1. **Unplug both NEMA 17 motors** before powering up.
2. Connect **`VMOT` (12V–24V)** and **`GND`** (and keep `RST` + `SLP` tied to `3V3` via ESP32 USB). Unlike A4988, DRV8825 generates its internal logic/reference voltage from `VMOT`, so `Vref` reads `0 V` if `VMOT` is unplugged.
3. Measure DC voltage from the **trimpot screw (`+`)** to **`GND` (`−`)**.
4. Set **`Vref = 0.45 V`** (`0.9 A` max current) as a safe starting point, or up to **`0.55–0.65 V`** (`1.1–1.3 A`) with heatsinks attached if you need extra holding torque.
5. **Unplug `VMOT`** and wait a few seconds for the 100 µF capacitors to discharge before reconnecting the motors.

> **Critical safety reminders:**
> 1. **Never connect `3V3` to `FAULT`** on DRV8825!
> 2. Verify board orientation using the **`EN` / `VMOT` silkscreen labels**, never the trimpot position (DRV8825 puts the trimpot at the `EN`/`VMOT` end — opposite from A4988!).
> 3. Never connect or disconnect motor wires while `VMOT` is powered.
> 4. Always install a **100 µF (≥35V)** capacitor across `VMOT` and `GND` right next to each DRV8825.

---

## 5. Runtime-Editable Arm Geometry & Drive (Web UI / Serial)

Link lengths (`L1`, `L2`), joint limits (`J1/J2 Min & Max`), home angles, motor pinion tooth counts (`M1/M2`), microstepping (`1..32`), and **M1/M2 direction inversion** can all be edited live without reflashing:
- **Web UI:** Open the **Settings** tab → **Arm Geometry & Drive (Saved to Flash)** → edits update inverse kinematics, step scaling, motor direction, and the live whiteboard reach map immediately.
- **Serial (`115200` baud):** `GEOM` to print current values, or `GEOM <L1_mm> <L2_mm>` to update link lengths and save to flash.
