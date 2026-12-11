#pragma once

#include <AccelStepper.h>
#include <Arduino.h>
#if defined(ESP32)
#include <ESP32Servo.h>
#else
#include <Servo.h>
#endif
#include "config.h"
#include "kinematics.h"

// Zero-heap polyline buffer (safe for 8 KB SRAM ATmega2560 as well as LPC176x and ESP32)
struct PathBuffer {
  Vec2     points[Config::MAX_PATH_POINTS];
  uint16_t polyStarts[Config::MAX_POLYLINES];
  uint16_t polyLengths[Config::MAX_POLYLINES];
  uint16_t pointCount = 0;
  uint16_t polyCount  = 0;

  void clear() {
    pointCount = 0;
    polyCount  = 0;
  }

  bool empty() const { return pointCount == 0 || polyCount == 0; }

  bool startPoly() {
    if (polyCount >= Config::MAX_POLYLINES) return false;
    polyStarts[polyCount]  = pointCount;
    polyLengths[polyCount] = 0;
    ++polyCount;
    return true;
  }

  bool addPoint(const Vec2& pt) {
    if (pointCount >= Config::MAX_PATH_POINTS) return false;
    if (polyCount == 0 && !startPoly()) return false;
    points[pointCount++] = pt;
    ++polyLengths[polyCount - 1];
    return true;
  }
};

// AccelStepper subclass enforcing explicit DIR setup time before STEP rising edge
// and configurable STEP pulse width (required for DRV8825 on a 240 MHz ESP32:
// t_SU(STEP) >= 650 ns, t_H(STEP) >= 650 ns, t_WH/t_WL >= 1.9 us).
class StepDirStepper : public AccelStepper {
 public:
  StepDirStepper(uint8_t stepPin, uint8_t dirPin,
                 uint16_t dirSetupUs = Config::DIR_SETUP_US,
                 uint16_t stepPulseUs = Config::STEP_PULSE_US)
      : AccelStepper(AccelStepper::DRIVER, stepPin, dirPin),
        dirSetupUs_(dirSetupUs),
        stepPulseUs_(stepPulseUs) {}

  void setDirInverted(bool dirInvert) {
    setPinsInverted(dirInvert, false, false);
    lastDir_ = -1;
  }

 protected:
  void step1(long step) override {
    (void)step;
    const uint8_t dirMask = _direction ? 0b10 : 0b00;
    if (lastDir_ != static_cast<int8_t>(_direction)) {
      setOutputPins(dirMask);
      if (dirSetupUs_ > 0) delayMicroseconds(dirSetupUs_);
      lastDir_ = static_cast<int8_t>(_direction);
    }
    setOutputPins(dirMask | 0b01);  // STEP HIGH
    delayMicroseconds(stepPulseUs_);
    setOutputPins(dirMask);         // STEP LOW
  }

 private:
  uint16_t dirSetupUs_;
  uint16_t stepPulseUs_;
  int8_t   lastDir_ = -1;
};

class Arm {
 public:
  using PollFn = void (*)();

  Arm();

  void begin(PollFn pollFn = nullptr);

  // Runtime tuning (can be updated from WebApp / NVS without reboot)
  void setPenConfig(int upUs, int downUs, uint16_t settleMs);
  void setSpeedConfig(float drawMmS, float travelDegS);
  void setMechanicsConfig(uint8_t m1Teeth, uint8_t m2Teeth, uint8_t microsteps,
                          float j1HomeDeg, float j2HomeDeg,
                          bool m1InvertDir = Config::M1_INVERT_DIR,
                          bool m2InvertDir = Config::M2_INVERT_DIR);
  void setPenPulseRaw(int pulseUs);

  // State & configuration
  void setEnabled(bool enabled);
  bool isEnabled() const { return motorsEnabled_; }
  bool isHomed() const { return homed_; }

  bool setZero(float j1Deg = Config::DEFAULT_ZERO_J1_DEG,
               float j2Deg = Config::DEFAULT_ZERO_J2_DEG);
  void setPen(bool down);
  bool isPenDown() const { return penDown_; }

  // Endstop readings
  bool isJ1EndstopHit() const;
  bool isJ2EndstopHit() const;

  // Progress tracking for multi-character text / multi-stroke drawings
  uint16_t progressDone() const { return progressDone_; }
  uint16_t progressTotal() const { return progressTotal_; }
  void     resetProgress() { progressDone_ = 0; progressTotal_ = 0; }

  // Coaxial endstop homing:
  // - homeJ1() co-rotates Motor 2 at 0.75 * Motor 1 speed to hold elbow angle constant
  // - homeJ2() holds Motor 1 fixed while Motor 2 drives elbow CW to -145 deg switch
  bool home();
  bool homeJ1();
  bool homeJ2();
  bool park();

  Joints currentJoints() const;
  Vec2   currentPos() const;

  // Stop control (safe to call from poll callback / web handler)
  void requestStop();
  void clearStop() { stopRequested_ = false; }
  bool isStopRequested() const { return stopRequested_; }

  // Motion primitives
  bool moveJoints(const Joints& target);
  bool travelTo(const Vec2& target);  // Pen up + rapid joint move
  bool drawTo(const Vec2& target);    // Pen down + straight Cartesian line
  bool lineTo(const Vec2& target);    // Straight Cartesian line (keeps pen state)

  // Text writing on the 2D XY plane
  bool writeText(const char* text, float startX, float startY,
                 float charHeightMm = Config::DEFAULT_CHAR_HEIGHT,
                 float angleDeg = 0.0f);

  // Freehand / vector polyline paths on the 2D XY plane
  bool drawPaths(const PathBuffer& paths);

 private:
  long   j1StepsFor(const Joints& j) const;
  long   j2StepsFor(const Joints& j) const;
  Joints stepsToJoints(long s1, long s2) const;
  static bool   readEndstop(uint8_t pin);

  bool runBothUntilEndstop(float v1StepsS, float v2StepsS, uint8_t endstopPin,
                           bool wantHit, uint32_t timeoutMs);
  bool moveMotorsRelative(long d1, long d2, float maxV1, float maxV2,
                          float maxA1, float maxA2);

  void pump();
  void waitMs(uint32_t ms);
  void resetSteppersToCurrent();
  void haltSteppers();

  StepDirStepper m1_;  // Motor 1: Shoulder 19T -> 60T (60/19 ≈ 3.158:1)
  StepDirStepper m2_;  // Motor 2: Coaxial Elbow 19T -> 48T + 60T/90T belt (2.526*j1 + 3.789*j2)
  Servo        pen_;
  PollFn       pollFn_ = nullptr;

  int      penUpUs_         = Config::PEN_UP_US;
  int      penDownUs_       = Config::PEN_DOWN_US;
  uint16_t penSettleMs_     = Config::PEN_SETTLE_MS;
  float    drawSpeedMmS_    = Config::DRAW_SPEED_MM_S;
  float    travelSpeedDegS_ = Config::TRAVEL_SPEED_DEG_S;

  float    motorStepsPerDeg_      = Config::MOTOR_STEPS_PER_DEG;
  float    j1GearRatio_           = Config::J1_GEAR_RATIO;
  float    j2GearRatio_           = Config::J2_GEAR_RATIO;
  float    coaxialCoupling_       = Config::COAXIAL_COUPLING;
  float    j1StepsPerDeg_         = Config::J1_STEPS_PER_DEG;
  float    j2StepsPerDeg_         = Config::J2_STEPS_PER_DEG;
  float    m2CoupledStepsPerJ1Deg_= Config::M2_COUPLED_STEPS_PER_J1_DEG;
  float    j1HomeDeg_             = Config::J1_HOME_ANGLE_DEG;
  float    j2HomeDeg_             = Config::J2_HOME_ANGLE_DEG;
  bool     initialized_           = false;

  uint16_t progressDone_  = 0;
  uint16_t progressTotal_ = 0;

  bool          penDown_       = false;
  bool          motorsEnabled_ = false;
  bool          homed_         = false;
  volatile bool stopRequested_ = false;
};
