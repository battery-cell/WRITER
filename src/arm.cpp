#include "arm.h"

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include "font.h"

Arm::Arm()
    : m1_(Config::J1_STEP, Config::J1_DIR),
      m2_(Config::J2_STEP, Config::J2_DIR) {}

long Arm::j1StepsFor(const Joints& j) const {
  return lroundf(j.j1 * j1StepsPerDeg_);
}

long Arm::j2StepsFor(const Joints& j) const {
  return lroundf((coaxialCoupling_ * j.j1 + j2GearRatio_ * j.j2) *
                 motorStepsPerDeg_);
}

Joints Arm::stepsToJoints(long s1, long s2) const {
  const float j1    = static_cast<float>(s1) / j1StepsPerDeg_;
  const float m2Deg = static_cast<float>(s2) / motorStepsPerDeg_;
  const float j2    = (m2Deg - coaxialCoupling_ * j1) / j2GearRatio_;
  return {j1, j2};
}

bool Arm::readEndstop(uint8_t pin) {
  const int level = digitalRead(pin);
  return Config::ENDSTOP_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
}

bool Arm::isJ1EndstopHit() const { return readEndstop(Config::J1_ENDSTOP); }
bool Arm::isJ2EndstopHit() const { return readEndstop(Config::J2_ENDSTOP); }

void Arm::setPenConfig(int upUs, int downUs, uint16_t settleMs) {
  penUpUs_     = constrain(upUs, 500, 2500);
  penDownUs_   = constrain(downUs, 500, 2500);
  penSettleMs_ = constrain(settleMs, static_cast<uint16_t>(20), static_cast<uint16_t>(1500));
  pen_.writeMicroseconds(penDown_ ? penDownUs_ : penUpUs_);
}

void Arm::setSpeedConfig(float drawMmS, float travelDegS) {
  drawSpeedMmS_    = constrain(drawMmS, 5.0f, 150.0f);
  travelSpeedDegS_ = constrain(travelDegS, 10.0f, 180.0f);
}

void Arm::setMechanicsConfig(uint8_t m1Teeth, uint8_t m2Teeth, uint8_t microsteps,
                             float j1HomeDeg, float j2HomeDeg,
                             bool m1InvertDir, bool m2InvertDir) {
  const Joints prev = initialized_ ? currentJoints()
                                   : Joints{Config::DEFAULT_ZERO_J1_DEG, Config::DEFAULT_ZERO_J2_DEG};
  const float t1 = static_cast<float>(constrain(m1Teeth, static_cast<uint8_t>(8), static_cast<uint8_t>(60)));
  const float t2 = static_cast<float>(constrain(m2Teeth, static_cast<uint8_t>(8), static_cast<uint8_t>(60)));
  const float ms = (microsteps == 1 || microsteps == 2 || microsteps == 4 ||
                    microsteps == 8 || microsteps == 16 || microsteps == 32)
                       ? static_cast<float>(microsteps)
                       : Config::MICROSTEPS;

  motorStepsPerDeg_       = (Config::FULL_STEPS * ms) / 360.0f;
  j1GearRatio_            = 60.0f / t1;
  coaxialCoupling_        = 48.0f / t2;
  j2GearRatio_            = coaxialCoupling_ * Config::J2_STAGE2_RATIO;
  j1StepsPerDeg_          = motorStepsPerDeg_ * j1GearRatio_;
  j2StepsPerDeg_          = motorStepsPerDeg_ * j2GearRatio_;
  m2CoupledStepsPerJ1Deg_ = motorStepsPerDeg_ * coaxialCoupling_;
  j1HomeDeg_              = j1HomeDeg;
  j2HomeDeg_              = j2HomeDeg;

  m1_.setDirInverted(m1InvertDir);
  m2_.setDirInverted(m2InvertDir);

  if (initialized_) {
    m1_.setCurrentPosition(j1StepsFor(prev));
    m2_.setCurrentPosition(j2StepsFor(prev));
  }
}

void Arm::setPenPulseRaw(int pulseUs) {
  pen_.writeMicroseconds(constrain(pulseUs, 500, 2500));
}

void Arm::begin(PollFn pollFn) {
  pollFn_ = pollFn;

  pinMode(Config::J1_ENDSTOP, INPUT_PULLUP);
  pinMode(Config::J2_ENDSTOP, INPUT_PULLUP);

  pinMode(Config::J1_EN, OUTPUT);
  if (Config::J2_EN != Config::J1_EN) {
    pinMode(Config::J2_EN, OUTPUT);
  }
  setEnabled(true);

  m1_.enableOutputs();
  m2_.enableOutputs();
  m1_.setMinPulseWidth(Config::STEP_PULSE_US);
  m2_.setMinPulseWidth(Config::STEP_PULSE_US);
  m1_.setDirInverted(Config::M1_INVERT_DIR);
  m2_.setDirInverted(Config::M2_INVERT_DIR);

#if defined(ESP32)
  pen_.setPeriodHertz(50);
#endif
  pen_.attach(Config::PEN_SERVO, 500, 2500);
  pen_.writeMicroseconds(penUpUs_);
  penDown_ = false;

  setZero(Config::DEFAULT_ZERO_J1_DEG, Config::DEFAULT_ZERO_J2_DEG);
  homed_ = false;
  initialized_ = true;
}

void Arm::setEnabled(bool enabled) {
  motorsEnabled_ = enabled;
  const uint8_t level = enabled ? LOW : HIGH;
  digitalWrite(Config::J1_EN, level);
  if (Config::J2_EN != Config::J1_EN) {
    digitalWrite(Config::J2_EN, level);
  }
  if (enabled) {
    // DRV8825 requires >= 650 ns after nEN goes LOW before the first STEP edge
    delayMicroseconds(5);
  } else {
    homed_ = false;
  }
}

bool Arm::setZero(float j1Deg, float j2Deg) {
  const Joints j{j1Deg, j2Deg};
  if (!Kinematics::jointsInLimits(j)) return false;
  m1_.setCurrentPosition(j1StepsFor(j));
  m2_.setCurrentPosition(j2StepsFor(j));
  homed_ = true;
  return true;
}

void Arm::setPen(bool down) {
  if (down && stopRequested_) return;
  const bool changed = (penDown_ != down);
  penDown_ = down;
  pen_.writeMicroseconds(down ? penDownUs_ : penUpUs_);
  if (changed) {
    waitMs(penSettleMs_);
  }
}

Joints Arm::currentJoints() const {
  return stepsToJoints(const_cast<StepDirStepper&>(m1_).currentPosition(),
                       const_cast<StepDirStepper&>(m2_).currentPosition());
}

Vec2 Arm::currentPos() const {
  return Kinematics::forward(currentJoints());
}

void Arm::requestStop() {
  stopRequested_ = true;
  penDown_ = false;
  pen_.writeMicroseconds(penUpUs_);
}

void Arm::pump() {
  if (pollFn_) pollFn_();
}

void Arm::waitMs(uint32_t ms) {
  const uint32_t start = millis();
  uint32_t lastPoll = start;
  while (millis() - start < ms) {
    if (millis() - lastPoll >= 15) {
      lastPoll = millis();
      pump();
      if (stopRequested_) break;
    }
    delay(1);
  }
}

void Arm::resetSteppersToCurrent() {
  m1_.setCurrentPosition(m1_.currentPosition());
  m2_.setCurrentPosition(m2_.currentPosition());
}

void Arm::haltSteppers() {
  m1_.stop();
  m2_.stop();
  const uint32_t start = millis();
  while ((m1_.isRunning() || m2_.isRunning()) && (millis() - start < 1000)) {
    m1_.run();
    m2_.run();
  }
  resetSteppersToCurrent();
}

bool Arm::runBothUntilEndstop(float v1StepsS, float v2StepsS, uint8_t endstopPin,
                              bool wantHit, uint32_t timeoutMs) {
  const bool runM1 = (fabsf(v1StepsS) >= 0.5f);
  const bool runM2 = (fabsf(v2StepsS) >= 0.5f);

  if (runM1) {
    m1_.setMaxSpeed(fabsf(v1StepsS));
    m1_.setSpeed(v1StepsS);
  }
  if (runM2) {
    m2_.setMaxSpeed(fabsf(v2StepsS));
    m2_.setSpeed(v2StepsS);
  }

  const uint32_t start = millis();
  uint32_t lastPoll = start;
  uint8_t confirm = 0;

  while (millis() - start < timeoutMs) {
    if (runM1) m1_.runSpeed();
    if (runM2) m2_.runSpeed();

    if (readEndstop(endstopPin) == wantHit) {
      if (++confirm >= 3) {
        resetSteppersToCurrent();
        return true;
      }
    } else {
      confirm = 0;
    }

    if (millis() - lastPoll >= 15) {
      lastPoll = millis();
      pump();
      if (stopRequested_) {
        resetSteppersToCurrent();
        return false;
      }
    }
  }

  resetSteppersToCurrent();
  return false;
}

bool Arm::moveMotorsRelative(long d1, long d2, float maxV1, float maxV2,
                             float maxA1, float maxA2) {
  const long a1 = labs(d1);
  const long a2 = labs(d2);
  if (a1 == 0 && a2 == 0) return true;

  const float rv = fmaxf(a1 > 0 ? a1 / maxV1 : 0.0f, a2 > 0 ? a2 / maxV2 : 0.0f);
  const float ra = fmaxf(a1 > 0 ? a1 / maxA1 : 0.0f, a2 > 0 ? a2 / maxA2 : 0.0f);

  m1_.setMaxSpeed(a1 > 0 ? fmaxf(1.0f, a1 / rv) : maxV1);
  m2_.setMaxSpeed(a2 > 0 ? fmaxf(1.0f, a2 / rv) : maxV2);
  m1_.setAcceleration(a1 > 0 ? fmaxf(1.0f, a1 / ra) : maxA1);
  m2_.setAcceleration(a2 > 0 ? fmaxf(1.0f, a2 / ra) : maxA2);

  m1_.move(d1);
  m2_.move(d2);

  uint32_t lastPoll = millis();
  while (m1_.distanceToGo() != 0 || m2_.distanceToGo() != 0) {
    m1_.run();
    m2_.run();
    if (millis() - lastPoll >= 15) {
      lastPoll = millis();
      pump();
      if (stopRequested_) {
        haltSteppers();
        return false;
      }
    }
  }

  resetSteppersToCurrent();
  return true;
}

bool Arm::homeJ1() {
  if (!motorsEnabled_ || stopRequested_) return false;
  setPen(false);

  const float dir = (Config::J1_HOME_DIR >= 0) ? 1.0f : -1.0f;

  // Coaxial coupling: Motor 2 runs at coaxialCoupling_ / j1GearRatio_
  // of Motor 1 speed so relative elbow angle j2 remains unchanged while homing J1.
  const float fastV1 = Config::HOME_SPEED_DEG_S * j1StepsPerDeg_;
  const float fastV2 = Config::HOME_SPEED_DEG_S * m2CoupledStepsPerJ1Deg_;
  const float slowV1 = Config::HOME_SLOW_DEG_S  * j1StepsPerDeg_;
  const float slowV2 = Config::HOME_SLOW_DEG_S  * m2CoupledStepsPerJ1Deg_;
  const float accel1 = Config::JOINT_ACCEL_DEG_S2 * j1StepsPerDeg_;
  const float accel2 = Config::JOINT_ACCEL_DEG_S2 * m2CoupledStepsPerJ1Deg_;

  auto moveJ1Coupled = [&](float degJ1) -> bool {
    const long d1 = lroundf(degJ1 * j1StepsPerDeg_);
    const long d2 = lroundf(degJ1 * m2CoupledStepsPerJ1Deg_);
    return moveMotorsRelative(d1, d2, fastV1, fastV2, accel1, accel2);
  };

  if (Config::J1_PREHOME_STRAIGHTEN_DEG > 0.0f) {
    if (!moveJ1Coupled(-dir * Config::J1_PREHOME_STRAIGHTEN_DEG)) return false;
  }

  if (readEndstop(Config::J1_ENDSTOP)) {
    if (!runBothUntilEndstop(-dir * fastV1, -dir * fastV2, Config::J1_ENDSTOP,
                             false, Config::HOME_TIMEOUT_MS / 2)) {
      return false;
    }
    if (!moveJ1Coupled(-dir * Config::HOME_BACKOFF_DEG)) return false;
  }

  if (!runBothUntilEndstop(dir * fastV1, dir * fastV2, Config::J1_ENDSTOP,
                           true, Config::HOME_TIMEOUT_MS)) {
    return false;
  }

  if (!moveJ1Coupled(-dir * Config::HOME_BACKOFF_DEG)) return false;

  if (!runBothUntilEndstop(dir * slowV1, dir * slowV2, Config::J1_ENDSTOP,
                           true, Config::HOME_TIMEOUT_MS)) {
    return false;
  }

  const float prevJ2 = currentJoints().j2;
  const Joints latched{j1HomeDeg_, prevJ2};
  m1_.setCurrentPosition(j1StepsFor(latched));
  m2_.setCurrentPosition(j2StepsFor(latched));

  if (Config::HOME_PULLOFF_DEG > 0.0f) {
    if (!moveJ1Coupled(-dir * Config::HOME_PULLOFF_DEG)) return false;
  }

  return true;
}

bool Arm::homeJ2() {
  if (!motorsEnabled_ || stopRequested_) return false;
  setPen(false);

  const float dir = (Config::J2_HOME_DIR >= 0) ? 1.0f : -1.0f;

  // Motor 1 stays stationary; Motor 2 drives elbow relative angle j2 (4.5:1)
  const float fastV2 = Config::HOME_SPEED_DEG_S * j2StepsPerDeg_;
  const float slowV2 = Config::HOME_SLOW_DEG_S  * j2StepsPerDeg_;
  const float accel2 = Config::JOINT_ACCEL_DEG_S2 * j2StepsPerDeg_;

  auto moveJ2Only = [&](float degJ2) -> bool {
    const long d2 = lroundf(degJ2 * j2StepsPerDeg_);
    return moveMotorsRelative(0, d2, 1.0f, fastV2, 1.0f, accel2);
  };

  if (Config::J2_PREHOME_STRAIGHTEN_DEG > 0.0f) {
    if (!moveJ2Only(-dir * Config::J2_PREHOME_STRAIGHTEN_DEG)) return false;
  }

  if (readEndstop(Config::J2_ENDSTOP)) {
    if (!runBothUntilEndstop(0.0f, -dir * fastV2, Config::J2_ENDSTOP,
                             false, Config::HOME_TIMEOUT_MS / 2)) {
      return false;
    }
    if (!moveJ2Only(-dir * Config::HOME_BACKOFF_DEG)) return false;
  }

  if (!runBothUntilEndstop(0.0f, dir * fastV2, Config::J2_ENDSTOP,
                           true, Config::HOME_TIMEOUT_MS)) {
    return false;
  }

  if (!moveJ2Only(-dir * Config::HOME_BACKOFF_DEG)) return false;

  if (!runBothUntilEndstop(0.0f, dir * slowV2, Config::J2_ENDSTOP,
                           true, Config::HOME_TIMEOUT_MS)) {
    return false;
  }

  const float curJ1 = currentJoints().j1;
  m2_.setCurrentPosition(j2StepsFor({curJ1, j2HomeDeg_}));

  if (Config::HOME_PULLOFF_DEG > 0.0f) {
    if (!moveJ2Only(-dir * Config::HOME_PULLOFF_DEG)) return false;
  }

  return true;
}

bool Arm::home() {
  homed_ = false;
  setPen(false);
  if (!homeJ1()) return false;
  if (!homeJ2()) return false;
  homed_ = true;
  return true;
}

bool Arm::park() {
  setPen(false);
  return moveJoints({Config::PARK_J1_DEG, Config::PARK_J2_DEG});
}

bool Arm::moveJoints(const Joints& target) {
  if (!motorsEnabled_ || stopRequested_) return false;
  if (!Kinematics::jointsInLimits(target)) return false;

  const long s1 = j1StepsFor(target);
  const long s2 = j2StepsFor(target);
  const long d1 = s1 - m1_.currentPosition();
  const long d2 = s2 - m2_.currentPosition();
  if (d1 == 0 && d2 == 0) return true;

  const float maxV1 = travelSpeedDegS_ * j1StepsPerDeg_;
  const float maxV2 = travelSpeedDegS_ * j2StepsPerDeg_;
  const float maxA1 = Config::JOINT_ACCEL_DEG_S2 * j1StepsPerDeg_;
  const float maxA2 = Config::JOINT_ACCEL_DEG_S2 * j2StepsPerDeg_;

  return moveMotorsRelative(d1, d2, maxV1, maxV2, maxA1, maxA2);
}

bool Arm::travelTo(const Vec2& target) {
  Joints jTarget{};
  if (!Kinematics::inverse(target, currentJoints(), jTarget)) return false;
  setPen(false);
  return moveJoints(jTarget);
}

bool Arm::drawTo(const Vec2& target) {
  if (!motorsEnabled_ || stopRequested_) return false;
  if (!Kinematics::isSegmentReachable(currentPos(), target, currentJoints())) {
    return false;
  }
  setPen(true);
  if (stopRequested_) return false;
  return lineTo(target);
}

bool Arm::lineTo(const Vec2& target) {
  if (!motorsEnabled_ || stopRequested_) return false;

  const Joints startJ = currentJoints();
  const Vec2   start  = Kinematics::forward(startJ);
  if (!Kinematics::isSegmentReachable(start, target, startJ)) return false;

  const float dx   = target.x - start.x;
  const float dy   = target.y - start.y;
  const float dist = hypotf(dx, dy);
  if (dist < 1e-3f) return true;

  const int segments = (dist < Config::SEGMENT_MM)
                           ? 1
                           : static_cast<int>(ceilf(dist / Config::SEGMENT_MM));
  const float segDist = dist / static_cast<float>(segments);

  const float maxV1 = travelSpeedDegS_ * j1StepsPerDeg_;
  const float maxV2 = travelSpeedDegS_ * j2StepsPerDeg_;
  m1_.setMaxSpeed(maxV1);
  m2_.setMaxSpeed(maxV2);

  uint32_t lastPoll = millis();
  Joints prevJ = startJ;

  for (int i = 1; i <= segments; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(segments);
    Joints jTarget{};
    if (!Kinematics::inverse({start.x + dx * t, start.y + dy * t}, prevJ, jTarget)) {
      resetSteppersToCurrent();
      return false;
    }
    prevJ = jTarget;

    const long s1 = j1StepsFor(jTarget);
    const long s2 = j2StepsFor(jTarget);
    const long d1 = s1 - m1_.currentPosition();
    const long d2 = s2 - m2_.currentPosition();
    if (d1 == 0 && d2 == 0) continue;

    float segTime = segDist / drawSpeedMmS_;
    const float minT1 = fabsf(static_cast<float>(d1)) / maxV1;
    const float minT2 = fabsf(static_cast<float>(d2)) / maxV2;
    if (minT1 > segTime) segTime = minT1;
    if (minT2 > segTime) segTime = minT2;

    if (d1 != 0) {
      float v1 = static_cast<float>(d1) / segTime;
      if (fabsf(v1) < 1.0f) v1 = (d1 > 0) ? 1.0f : -1.0f;
      m1_.moveTo(s1);
      m1_.setSpeed(v1);
    }
    if (d2 != 0) {
      float v2 = static_cast<float>(d2) / segTime;
      if (fabsf(v2) < 1.0f) v2 = (d2 > 0) ? 1.0f : -1.0f;
      m2_.moveTo(s2);
      m2_.setSpeed(v2);
    }

    while (m1_.distanceToGo() != 0 || m2_.distanceToGo() != 0) {
      if (m1_.distanceToGo() != 0) m1_.runSpeed();
      if (m2_.distanceToGo() != 0) m2_.runSpeed();

      if (millis() - lastPoll >= 15) {
        lastPoll = millis();
        pump();
        if (stopRequested_) {
          resetSteppersToCurrent();
          return false;
        }
      }
    }
  }

  resetSteppersToCurrent();
  return true;
}

bool Arm::writeText(const char* text, float startX, float startY,
                    float charHeightMm, float angleDeg) {
  if (!text || !motorsEnabled_ || stopRequested_ || charHeightMm <= 1.0f) {
    return false;
  }

  const float scale = charHeightMm / StrokeFont::GRID_H;
  const float rad   = Kinematics::degToRad(angleDeg);
  const float cosA  = cosf(rad);
  const float sinA  = sinf(rad);

  auto toWorld = [&](float lx, float ly) -> Vec2 {
    return {
      startX + (lx * cosA - ly * sinA) * scale,
      startY + (lx * sinA + ly * cosA) * scale
    };
  };

  // Validate all strokes are inside the reachable workspace and count drawable glyphs
  uint16_t totalChars = 0;
  {
    Joints hintJ = currentJoints();
    float cx = 0.0f;
    float cy = 0.0f;
    for (const char* p = text; *p; ++p) {
      if (*p == '\r') continue;
      if (*p == '\n') {
        cx = 0.0f;
        cy -= StrokeFont::LINE_ADVANCE;
        continue;
      }
      if (*p == ' ' || *p == '\t') {
        cx += StrokeFont::CHAR_ADVANCE;
        continue;
      }
      const uint8_t* glyph = StrokeFont::lookup(*p);
      if (!glyph) {
        cx += StrokeFont::CHAR_ADVANCE;
        continue;
      }
      ++totalChars;

      bool hasPrev = false;
      Vec2 prev{};
      for (int i = 0;; ++i) {
        const uint8_t code = StrokeFont::readGlyphByte(glyph, i);
        if (code == StrokeFont::END_GLYPH) break;
        if (code == StrokeFont::PEN_UP) {
          hasPrev = false;
          continue;
        }
        const Vec2 pt = toWorld(cx + StrokeFont::pointX(code),
                                cy + StrokeFont::pointY(code));
        Joints j{};
        if (!Kinematics::inverse(pt, hintJ, j)) return false;
        if (hasPrev && !Kinematics::isSegmentReachable(prev, pt, hintJ)) return false;
        hintJ = j;
        prev = pt;
        hasPrev = true;
      }
      cx += StrokeFont::CHAR_ADVANCE;
    }
  }

  progressDone_  = 0;
  progressTotal_ = totalChars;

  // Execute strokes
  float cx = 0.0f;
  float cy = 0.0f;
  for (const char* p = text; *p && !stopRequested_; ++p) {
    if (*p == '\r') continue;
    if (*p == '\n') {
      cx = 0.0f;
      cy -= StrokeFont::LINE_ADVANCE;
      continue;
    }
    if (*p == ' ' || *p == '\t') {
      cx += StrokeFont::CHAR_ADVANCE;
      continue;
    }

    const uint8_t* glyph = StrokeFont::lookup(*p);
    if (!glyph) {
      cx += StrokeFont::CHAR_ADVANCE;
      continue;
    }

    bool penUpNext = true;
    for (int i = 0;; ++i) {
      if (stopRequested_) break;
      const uint8_t code = StrokeFont::readGlyphByte(glyph, i);
      if (code == StrokeFont::END_GLYPH) break;
      if (code == StrokeFont::PEN_UP) {
        penUpNext = true;
        continue;
      }

      const Vec2 pt = toWorld(cx + StrokeFont::pointX(code),
                              cy + StrokeFont::pointY(code));
      if (penUpNext) {
        if (!travelTo(pt)) {
          setPen(false);
          return false;
        }
        setPen(true);
        penUpNext = false;
      } else {
        if (!lineTo(pt)) {
          setPen(false);
          return false;
        }
      }
    }

    ++progressDone_;
    cx += StrokeFont::CHAR_ADVANCE;
  }

  setPen(false);
  return !stopRequested_;
}

bool Arm::drawPaths(const PathBuffer& paths) {
  if (paths.empty() || !motorsEnabled_ || stopRequested_) return false;

  // Validate all strokes before putting pen down
  uint16_t totalSegments = 0;
  {
    Joints hintJ = currentJoints();
    for (uint16_t pi = 0; pi < paths.polyCount; ++pi) {
      const uint16_t start = paths.polyStarts[pi];
      const uint16_t len   = paths.polyLengths[pi];
      if (len == 0) continue;
      Joints j{};
      if (!Kinematics::inverse(paths.points[start], hintJ, j)) return false;
      hintJ = j;
      if (len == 1) {
        ++totalSegments;
        continue;
      }
      for (uint16_t i = 1; i < len; ++i) {
        const Vec2& p0 = paths.points[start + i - 1];
        const Vec2& p1 = paths.points[start + i];
        if (!Kinematics::isSegmentReachable(p0, p1, hintJ)) {
          return false;
        }
        if (!Kinematics::inverse(p1, hintJ, j)) return false;
        hintJ = j;
        ++totalSegments;
      }
    }
  }

  if (totalSegments == 0) return false;
  progressDone_  = 0;
  progressTotal_ = totalSegments;

  for (uint16_t pi = 0; pi < paths.polyCount; ++pi) {
    if (stopRequested_) break;
    const uint16_t start = paths.polyStarts[pi];
    const uint16_t len   = paths.polyLengths[pi];
    if (len == 0) continue;

    if (!travelTo(paths.points[start])) {
      setPen(false);
      return false;
    }
    setPen(true);
    if (stopRequested_) break;

    if (len == 1) {
      // Single dot tap
      waitMs(60);
      ++progressDone_;
    } else {
      for (uint16_t i = 1; i < len && !stopRequested_; ++i) {
        if (!lineTo(paths.points[start + i])) {
          setPen(false);
          return false;
        }
        ++progressDone_;
      }
    }
    setPen(false);
  }

  setPen(false);
  return !stopRequested_;
}
