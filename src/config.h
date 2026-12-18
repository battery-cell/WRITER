#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(ARDUINO_ARCH_LPC176X) || defined(WRITER_BOARD_SKR_V1_4)
#include <pinmapping.h>
#endif

namespace Config {

// ================= BOARD & PINS =================
#if defined(WRITER_BOARD_MKS_GEN_V1_4) || defined(__AVR_ATmega2560__) || defined(ARDUINO_ARCH_AVR)

constexpr const char* BOARD_NAME = "MKS_GEN_V1_4_ATMEGA2560";

// Makerbase MKS Gen V1.4 (ATmega2560, RAMPS 1.4-compatible pinout)
// Standalone Step/Dir drivers (DRV8825 / A4988 / TMC2209 standalone) in X & Y slots
// Motor 1 (X slot): Shoulder NEMA 17 (19T pinion -> 60T Shoulder_Hub_60T_Gear)
constexpr uint8_t J1_STEP    = 54;  // X_STEP (A0 / PF0)
constexpr uint8_t J1_DIR     = 55;  // X_DIR  (A1 / PF1)
constexpr uint8_t J1_EN      = 38;  // X_ENABLE (PD7, Active LOW)
// Motor 2 (Y slot): Coaxial Elbow NEMA 17 (19T pinion -> 48T Transfer_Gear_48T -> 60T/90T GT2 belt)
constexpr uint8_t J2_STEP    = 60;  // Y_STEP (A6 / PF6)
constexpr uint8_t J2_DIR     = 61;  // Y_DIR  (A7 / PF7)
constexpr uint8_t J2_EN      = 56;  // Y_ENABLE (A2 / PF2, Active LOW)
constexpr uint8_t PEN_SERVO  = 11;  // SERVOS header D11 / SERVO0 (PB5, S | +5V | GND)

// KW10-Z1P micro limit switches plugged into X- and Y- endstop headers (S + GND)
constexpr uint8_t J1_ENDSTOP = 3;   // X_MIN / X- (PE5, Shoulder)
constexpr uint8_t J2_ENDSTOP = 14;  // Y_MIN / Y- (PJ1, Elbow)

// Keep buffers comfortably within ATmega2560's 8 KB SRAM
constexpr size_t MAX_PATH_POINTS = 160;
constexpr size_t MAX_POLYLINES   = 32;
constexpr size_t MAX_TEXT_LEN    = 192;

#elif defined(ARDUINO_ARCH_LPC176X) || defined(WRITER_BOARD_SKR_V1_4)

#if defined(MCU_LPC1769) || (defined(F_CPU) && F_CPU >= 120000000L)
constexpr const char* BOARD_NAME = "SKR_V1_4_TURBO_LPC1769";
#else
constexpr const char* BOARD_NAME = "SKR_V1_4_LPC1768";
#endif

// BIGTREETECH SKR V1.4 / V1.4 Turbo (NXP LPC1768 / LPC1769)
// Standalone Step/Dir drivers (DRV8825 / A4988 / TMC2209 standalone) in X & Y slots
// Motor 1 (X slot): Shoulder NEMA 17 (19T pinion -> 60T Shoulder_Hub_60T_Gear)
constexpr uint8_t J1_STEP    = P2_02;  // X_STEP
constexpr uint8_t J1_DIR     = P2_06;  // X_DIR
constexpr uint8_t J1_EN      = P2_01;  // X_ENABLE (Active LOW)
// Motor 2 (Y slot): Coaxial Elbow NEMA 17 (19T pinion -> 48T Transfer_Gear_48T -> 60T/90T GT2 belt)
constexpr uint8_t J2_STEP    = P0_19;  // Y_STEP
constexpr uint8_t J2_DIR     = P0_20;  // Y_DIR
constexpr uint8_t J2_EN      = P2_08;  // Y_ENABLE (Active LOW)
constexpr uint8_t PEN_SERVO  = P2_00;  // SERVOS header (GND | +5V | P2_00, Hardware PWM1.1)

// KW10-Z1P micro limit switches plugged into X-STOP and Y-STOP headers (Signal + GND)
constexpr uint8_t J1_ENDSTOP = P1_29;  // X-STOP (Shoulder)
constexpr uint8_t J2_ENDSTOP = P1_28;  // Y-STOP (Elbow)

// Keep polyline buffer safely within the LPC1768's 32 KB SRAM
constexpr size_t MAX_PATH_POINTS = 400;
constexpr size_t MAX_POLYLINES   = 64;
constexpr size_t MAX_TEXT_LEN    = 512;

#else

constexpr const char* BOARD_NAME = "ESP32_NODEMCU_32S";

// NodeMCU-32S + DRV8825 / A4988 / TMC2209
// Motor 1: Shoulder NEMA 17 (19T pinion -> 60T Shoulder_Hub_60T_Gear)
constexpr uint8_t J1_STEP    = 19;
constexpr uint8_t J1_DIR     = 21;
constexpr uint8_t J1_EN      = 13;  // Active LOW (shared with J2_EN on ESP32)
// Motor 2: Coaxial Elbow NEMA 17 (19T pinion -> 48T Transfer_Gear_48T -> 60T/90T GT2 belt)
constexpr uint8_t J2_STEP    = 22;
constexpr uint8_t J2_DIR     = 23;
constexpr uint8_t J2_EN      = 13;  // Active LOW (shared with J1_EN on ESP32)
constexpr uint8_t PEN_SERVO  = 18;  // SG90 micro servo (20T pinion + vertical rack)

// KW10-Z1P micro limit switches (from generate_writer.py / cad/Writer.FCStd:
// LimitSwitch_Shoulder_KW10_Z1P on Base_Plate, LimitSwitch_Elbow_KW10_Z1P on Elbow_Base)
constexpr uint8_t J1_ENDSTOP = 16;
constexpr uint8_t J2_ENDSTOP = 17;

constexpr size_t MAX_PATH_POINTS = 1500;
constexpr size_t MAX_POLYLINES   = 128;
constexpr size_t MAX_TEXT_LEN    = 512;

#endif

// Stepper pulse timing (microseconds):
// DRV8825 requires >= 650 ns DIR setup/hold and >= 1.9 us STEP high/low width.
// Using 2 us DIR setup + 5 us STEP pulse gives safe margin on 100-240 MHz MCUs
// and stays fully compatible with A4988 and TMC2209.
constexpr uint16_t DIR_SETUP_US  = 2;
constexpr uint16_t STEP_PULSE_US = 5;

// true  = NO switch wired between GPIO and GND (INPUT_PULLUP, LOW when pressed)
// false = NC switch wired between GPIO and GND (INPUT_PULLUP, HIGH when pressed)
constexpr bool ENDSTOP_ACTIVE_LOW = false;

// ================= ARM GEOMETRY (from generate_writer.py / cad/Writer.FCStd) =================
// Upper arm: 48 mm Shoulder offset + 250 mm carbon pipes + 27 mm Elbow offset = 325.0 mm
// Forearm:   28 mm Forearm_Hub offset + 250 mm carbon pipes + 32 mm Pen_Head offset = 310.0 mm
constexpr float LINK1_MM   = 325.0f;
constexpr float LINK2_MM   = 310.0f;

// Revolute joint limits (world angle theta1 for shoulder, relative angle theta2 for elbow):
//   j1 =  -90 deg -> upper arm straight down (-Y whiteboard)
//   j1 =  -19 deg -> upper arm right, hitting LimitSwitch_Shoulder_KW10_Z1P
//   j1 = -170 deg -> upper arm left
//   j2 =    0 deg -> elbow fully extended (180 deg straight between upper arm and forearm)
//   j2 = -145 deg -> elbow folded CW, hitting LimitSwitch_Elbow_KW10_Z1P (cam_ang = +10 deg)
//   j2 = +145 deg -> elbow folded CCW (clear of switch all the way through 0 deg to +180 deg)
constexpr float J1_MIN_DEG = -170.0f;
constexpr float J1_MAX_DEG =  -19.0f;
constexpr float J2_MIN_DEG = -145.0f;
constexpr float J2_MAX_DEG =  145.0f;

// Preferred elbow branch when both elbow-right (-1) and elbow-left (+1) are equally close
constexpr float DEFAULT_ELBOW_SIGN = -1.0f;

// ================= COAXIAL DRIVE & STEPPER CALIBRATION =================
// DRV8825 microstepping jumpers: M2 -> 3V3 (M0, M1 open) = 1/16; M0+M1+M2 -> 3V3 = 1/32
// (Microsteps and direction inversion can also be changed live in the Web UI Settings.)
constexpr float FULL_STEPS    = 200.0f;
constexpr float MICROSTEPS    = 16.0f;
constexpr float MOTOR_STEPS_PER_DEG = (FULL_STEPS * MICROSTEPS) / 360.0f;

// Stage 1 (Shoulder): 19T motor pinion -> 60T Shoulder_Hub_60T_Gear (60/19 ≈ 3.158:1)
constexpr float J1_GEAR_RATIO    = 60.0f / 19.0f;  // 3.1578947f
// Stage 2 (Elbow base gear): 19T motor pinion -> 48T Transfer_Gear_48T (48/19 ≈ 2.526:1)
constexpr float J2_STAGE1_RATIO  = 48.0f / 19.0f;  // 2.5263158f
// Stage 3 (Elbow long GT2 belt): 60T Transfer_Pulley_60T -> 90T Elbow_Pulley_90T (1.5:1)
constexpr float J2_STAGE2_RATIO  = 90.0f / 60.0f;  // 1.5f
// Total elbow reduction: (48/19) * 1.5 = 72/19 ≈ 3.789:1
constexpr float J2_GEAR_RATIO    = J2_STAGE1_RATIO * J2_STAGE2_RATIO;  // 3.7894737f

// Coaxial coupling (from generate_writer.py: tr_ang = theta1 + 1.5 * theta2):
//   m1_deg = J1_GEAR_RATIO    * j1                         = (60/19) * j1
//   m2_deg = COAXIAL_COUPLING * j1 + J2_GEAR_RATIO * j2    = (48/19) * j1 + (72/19) * j2
// When j1 rotates by +1 deg with j2 held fixed, Motor 2 must rotate by +2.526 deg
// (i.e., exactly 0.80 * Motor 1 speed).
constexpr float COAXIAL_COUPLING = J2_STAGE1_RATIO;  // 2.5263158f

// External spur gears reverse rotation relative to NEMA 17 shaft (both shafts face -Z).
// Flip M1_INVERT_DIR or M2_INVERT_DIR if a motor moves opposite to +j1 / +j2.
constexpr bool M1_INVERT_DIR = false;
constexpr bool M2_INVERT_DIR = false;

constexpr float J1_STEPS_PER_DEG = MOTOR_STEPS_PER_DEG * J1_GEAR_RATIO;
constexpr float J2_STEPS_PER_DEG = MOTOR_STEPS_PER_DEG * J2_GEAR_RATIO;
constexpr float M2_COUPLED_STEPS_PER_J1_DEG = MOTOR_STEPS_PER_DEG * COAXIAL_COUPLING;

// ================= HOMING (J1 & J2 KW10-Z1P ENDSTOPS) =================
constexpr int8_t   J1_HOME_DIR        =  1;       // +1 (CCW) toward Shoulder switch at -19 deg
constexpr int8_t   J2_HOME_DIR        = -1;       // -1 (CW)  toward Elbow switch at -145 deg
constexpr float    J1_HOME_ANGLE_DEG  = -19.0f;   // J1 angle when Shoulder switch triggers
constexpr float    J2_HOME_ANGLE_DEG  = -145.0f;  // J2 angle when Elbow switch triggers (cam_ang=10 deg)
constexpr float    HOME_SPEED_DEG_S   = 20.0f;    // Fast seek speed (joint deg/s)
constexpr float    HOME_SLOW_DEG_S    =  5.0f;    // Slow precision touch-off speed (joint deg/s)
constexpr float    HOME_BACKOFF_DEG   =  6.0f;    // Back off before slow re-touch (deg)
constexpr float    HOME_PULLOFF_DEG   =  3.0f;    // Pull off switch after homing (deg)
constexpr float    J1_PREHOME_STRAIGHTEN_DEG = 20.0f;  // Move shoulder away before homing J1 so it doesn't snag on the motor (deg)
constexpr float    J2_PREHOME_STRAIGHTEN_DEG = 20.0f;  // Straighten elbow before homing J2 so belt doesn't bind (deg)
constexpr uint32_t HOME_TIMEOUT_MS    = 25000;    // Safety timeout per axis (ms)

// Default manual zero pose (straight down, elbow fully extended 180 deg)
constexpr float    DEFAULT_ZERO_J1_DEG = -90.0f;
constexpr float    DEFAULT_ZERO_J2_DEG =   0.0f;

// ================= MOTION TUNING =================
constexpr float TRAVEL_SPEED_DEG_S = 60.0f;   // Rapid (pen-up) joint speed (deg/s)
constexpr float JOINT_ACCEL_DEG_S2 = 240.0f;  // Joint acceleration for rapid moves (deg/s^2)
constexpr float DRAW_SPEED_MM_S    = 45.0f;   // Cartesian writing speed (pen-down)
constexpr float SEGMENT_MM         = 1.5f;    // Cartesian interpolation step length

// ================= PEN SERVO (SG90 Rack & Pinion) =================
constexpr int      PEN_UP_US     = 1000;
constexpr int      PEN_DOWN_US   = 1750;
constexpr uint16_t PEN_SETTLE_MS = 180;

// ================= DEFAULTS =================
// Centered in the continuous [-475..+475, y=-420] whiteboard writing zone
constexpr float DEFAULT_TEXT_X      = -120.0f;
constexpr float DEFAULT_TEXT_Y      = -420.0f;
constexpr float DEFAULT_CHAR_HEIGHT =   25.0f;

// ================= WIFI & NETWORK =================
// Leave WIFI_SSID empty to start in AP mode unless credentials are saved in NVS via WebApp.
constexpr const char* WIFI_SSID     = "";
constexpr const char* WIFI_PASS     = "";

constexpr const char* AP_SSID       = "PenWriter";
constexpr const char* AP_PASS       = "12345678";
constexpr const char* MDNS_HOSTNAME = "penwriter";

// Park pose after finishing a job (arm folded slightly right/up, clear of center whiteboard)
constexpr float PARK_J1_DEG = -45.0f;
constexpr float PARK_J2_DEG = -110.0f;

}  // namespace Config
