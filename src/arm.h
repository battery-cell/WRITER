#pragma once

#include <AccelStepper.h>
#include <ESP32Servo.h>
#include "config.h"
#include "kinematics.h"

class Arm {
 public:
  using PollFn = void (*)();

  Arm();

  void begin(PollFn pollFn = nullptr);

  // State & configuration
  void setEnabled(bool enabled);
  bool isEnabled() const { return motorsEnabled_; }
  bool isHomed() const { return homed_; }

  bool setZero(float j1Deg = 0.0f, float j2Deg = 0.0f);
  void setPen(bool down);
  bool isPenDown() const { return penDown_; }

  // Endstop readings
  bool isJ1EndstopHit() const;
  bool isJ2EndstopHit() const;

  // Endstop homing
  bool home();
  bool homeJ1();
  bool homeJ2();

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

 private:
  static long  j1ToSteps(float deg);
  static long  j2ToSteps(float deg);
  static float stepsToJ1(long steps);
  static float stepsToJ2(long steps);
  static bool  readEndstop(uint8_t pin);

  bool homeAxis(AccelStepper& stepper, float stepsPerDeg, uint8_t endstopPin,
                int8_t homeDir, float homeAngleDeg);

  void pump();
  void waitMs(uint32_t ms);
  void resetSteppersToCurrent();
  void haltSteppers();

  AccelStepper j1_;
  AccelStepper j2_;
  Servo        pen_;
  PollFn       pollFn_ = nullptr;

  bool          penDown_       = false;
  bool          motorsEnabled_ = false;
  bool          homed_         = false;
  volatile bool stopRequested_ = false;
};
