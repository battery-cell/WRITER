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

  bool setZero(float j1Deg = Config::DEFAULT_ZERO_J1_DEG,
               float j2Deg = Config::DEFAULT_ZERO_J2_DEG);
  void setPen(bool down);
  bool isPenDown() const { return penDown_; }

  // Endstop readings
  bool isJ1EndstopHit() const;
  bool isJ2EndstopHit() const;

  // Coaxial endstop homing:
  // - homeJ1() co-rotates Motor 2 at 0.75 * Motor 1 speed to hold elbow angle constant
  // - homeJ2() holds Motor 1 fixed while Motor 2 drives elbow CW to -145 deg switch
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
  static long   j1StepsFor(const Joints& j);
  static long   j2StepsFor(const Joints& j);
  static Joints stepsToJoints(long s1, long s2);
  static bool   readEndstop(uint8_t pin);

  bool runBothUntilEndstop(float v1StepsS, float v2StepsS, uint8_t endstopPin,
                           bool wantHit, uint32_t timeoutMs);
  bool moveMotorsRelative(long d1, long d2, float maxV1, float maxV2,
                          float maxA1, float maxA2);

  void pump();
  void waitMs(uint32_t ms);
  void resetSteppersToCurrent();
  void haltSteppers();

  AccelStepper m1_;  // Motor 1: Shoulder 15T -> 60T (4.0:1)
  AccelStepper m2_;  // Motor 2: Coaxial Elbow 16T -> 48T + 60T/90T belt (3.0*j1 + 4.5*j2)
  Servo        pen_;
  PollFn       pollFn_ = nullptr;

  bool          penDown_       = false;
  bool          motorsEnabled_ = false;
  bool          homed_         = false;
  volatile bool stopRequested_ = false;
};
