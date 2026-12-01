#pragma once

#include <stdint.h>

namespace Config {

// ================= PINS (NodeMCU-32S + TMC2209) =================
constexpr uint8_t J1_STEP    = 19;
constexpr uint8_t J1_DIR     = 21;
constexpr uint8_t J2_STEP    = 22;
constexpr uint8_t J2_DIR     = 23;
constexpr uint8_t DRIVER_EN  = 13;  // Active LOW
constexpr uint8_t PEN_SERVO  = 18;

// Endstop micro limit switches (from cad/Writer.FCStd:
// Micro_limit_switch001 on gantry_Mount, Micro_limit_switch003 on elbow_base)
constexpr uint8_t J1_ENDSTOP = 16;
constexpr uint8_t J2_ENDSTOP = 17;

// true  = NO switch wired between GPIO and GND (INPUT_PULLUP, LOW when pressed)
// false = NC switch wired between GPIO and GND (HIGH when pressed)
constexpr bool ENDSTOP_ACTIVE_LOW = false;

// ================= ARM GEOMETRY (from cad/Writer.FCStd) =================
// Measured pivot-to-pivot lengths (250 mm carbon pipes + printed joints)
constexpr float LINK1_MM   = 278.9f;
constexpr float LINK2_MM   = 279.1f;

// Revolute joint limits from cad/Writer.FCStd (Joint & Joint005)
constexpr float J1_MIN_DEG = -90.0f;
constexpr float J1_MAX_DEG =  35.0f;
constexpr float J2_MIN_DEG = -90.0f;
constexpr float J2_MAX_DEG =  90.0f;

// Elbow bend direction: -1.0f (elbow-right / clockwise) or +1.0f (elbow-left)
constexpr float ELBOW_SIGN = -1.0f;

// ================= STEPPER CALIBRATION =================
constexpr float FULL_STEPS    = 200.0f;
constexpr float MICROSTEPS    = 16.0f;

// Set to 45.0f / 20.0f (2.25f) if belt-driven with the 45T COGGERS pulley + 20T motor pulley
constexpr float J1_GEAR_RATIO = 1.0f;
constexpr float J2_GEAR_RATIO = 1.0f;

constexpr bool J1_INVERT_DIR  = false;
constexpr bool J2_INVERT_DIR  = false;

constexpr float J1_STEPS_PER_DEG = (FULL_STEPS * MICROSTEPS * J1_GEAR_RATIO) / 360.0f;
constexpr float J2_STEPS_PER_DEG = (FULL_STEPS * MICROSTEPS * J2_GEAR_RATIO) / 360.0f;

// ================= HOMING (J1 & J2 ENDSTOPS) =================
constexpr int8_t   J1_HOME_DIR       =  1;      // +1 or -1: direction toward J1 switch
constexpr int8_t   J2_HOME_DIR       =  1;      // +1 or -1: direction toward J2 switch
constexpr float    J1_HOME_ANGLE_DEG = 35.0f;   // J1 angle when J1_ENDSTOP triggers (deg)
constexpr float    J2_HOME_ANGLE_DEG = 90.0f;   // J2 angle when J2_ENDSTOP triggers (deg)
constexpr float    HOME_SPEED_DEG_S  = 25.0f;   // Fast seek speed (deg/s)
constexpr float    HOME_SLOW_DEG_S   =  6.0f;   // Slow precision touch-off speed (deg/s)
constexpr float    HOME_BACKOFF_DEG  =  5.0f;   // Back off before slow re-touch (deg)
constexpr float    HOME_PULLOFF_DEG  =  2.0f;   // Pull off switch after homing (deg)
constexpr uint32_t HOME_TIMEOUT_MS   = 20000;   // Safety timeout per axis (ms)

// ================= MOTION TUNING =================
constexpr float TRAVEL_SPEED_DEG_S = 90.0f;   // Rapid (pen-up) joint speed
constexpr float JOINT_ACCEL_DEG_S2 = 300.0f;  // Joint acceleration for rapid moves
constexpr float DRAW_SPEED_MM_S    = 40.0f;   // Cartesian writing speed (pen-down)
constexpr float SEGMENT_MM         = 1.5f;    // Cartesian interpolation step length

// ================= PEN SERVO =================
constexpr int      PEN_UP_US     = 1000;
constexpr int      PEN_DOWN_US   = 1800;
constexpr uint16_t PEN_SETTLE_MS = 180;

// ================= DEFAULTS =================
// Centered in the contiguous [-240..+360, y=-420] writing zone of the CAD arm
constexpr float DEFAULT_TEXT_X      = -100.0f;
constexpr float DEFAULT_TEXT_Y      = -420.0f;
constexpr float DEFAULT_CHAR_HEIGHT =   20.0f;

// ================= WIFI =================
// Leave WIFI_SSID empty to start directly in AP mode without waiting.
constexpr const char* WIFI_SSID = "";
constexpr const char* WIFI_PASS = "";

constexpr const char* AP_SSID = "PenWriter";
constexpr const char* AP_PASS = "12345678";

}  // namespace Config
