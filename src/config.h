#pragma once

#include <stdint.h>

namespace Config {

// ================= PINS (NodeMCU-32S + TMC2209) =================
// Motor 1: Shoulder NEMA 17 (15T pinion -> 60T Shoulder_Hub_60T_Gear)
constexpr uint8_t J1_STEP    = 19;
constexpr uint8_t J1_DIR     = 21;
// Motor 2: Coaxial Elbow NEMA 17 (16T pinion -> 48T Transfer_Gear_48T -> 60T/90T GT2 belt)
constexpr uint8_t J2_STEP    = 22;
constexpr uint8_t J2_DIR     = 23;
constexpr uint8_t DRIVER_EN  = 13;  // Active LOW
constexpr uint8_t PEN_SERVO  = 18;  // SG90 micro servo (20T pinion + vertical rack)

// KW10-Z1P micro limit switches (from generate_writer.py / cad/Writer.FCStd:
// LimitSwitch_Shoulder_KW10_Z1P on Base_Plate, LimitSwitch_Elbow_KW10_Z1P on Elbow_Base)
constexpr uint8_t J1_ENDSTOP = 16;
constexpr uint8_t J2_ENDSTOP = 17;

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
constexpr float FULL_STEPS    = 200.0f;
constexpr float MICROSTEPS    = 16.0f;
constexpr float MOTOR_STEPS_PER_DEG = (FULL_STEPS * MICROSTEPS) / 360.0f;

// Stage 1 (Shoulder): 15T motor pinion -> 60T Shoulder_Hub_60T_Gear (4.0:1)
constexpr float J1_GEAR_RATIO    = 60.0f / 15.0f;  // 4.0f
// Stage 2 (Elbow base gear): 16T motor pinion -> 48T Transfer_Gear_48T (3.0:1)
constexpr float J2_STAGE1_RATIO  = 48.0f / 16.0f;  // 3.0f
// Stage 3 (Elbow long GT2 belt): 60T Transfer_Pulley_60T -> 90T Elbow_Pulley_90T (1.5:1)
constexpr float J2_STAGE2_RATIO  = 90.0f / 60.0f;  // 1.5f
// Total elbow reduction: 3.0 * 1.5 = 4.5:1
constexpr float J2_GEAR_RATIO    = J2_STAGE1_RATIO * J2_STAGE2_RATIO;  // 4.5f

// Coaxial coupling (from generate_writer.py: tr_ang = theta1 + 1.5 * theta2):
//   m1_deg = J1_GEAR_RATIO    * j1                         = 4.0 * j1
//   m2_deg = COAXIAL_COUPLING * j1 + J2_GEAR_RATIO * j2    = 3.0 * j1 + 4.5 * j2
// When j1 rotates by +1 deg with j2 held fixed, Motor 2 must rotate by +3.0 deg
// (i.e., 0.75 * Motor 1 speed).
constexpr float COAXIAL_COUPLING = J2_STAGE1_RATIO;  // 3.0f

// External spur gears reverse rotation relative to NEMA 17 shaft (both shafts face -Z).
// Flip M1_INVERT_DIR or M2_INVERT_DIR if a motor moves opposite to +j1 / +j2.
constexpr bool M1_INVERT_DIR = true;
constexpr bool M2_INVERT_DIR = true;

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
