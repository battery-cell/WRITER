#include "arm.h"

#include <Arduino.h>
#include <math.h>
#include "font.h"

Arm::Arm()
    : j1_(AccelStepper::DRIVER, Config::J1_STEP, Config::J1_DIR),
      j2_(AccelStepper::DRIVER, Config::J2_STEP, Config::J2_DIR) {}

long Arm::j1ToSteps(float deg) {
  return lroundf(deg * Config::J1_STEPS_PER_DEG);
}

long Arm::j2ToSteps(float deg) {
  return lroundf(deg * Config::J2_STEPS_PER_DEG);
}

float Arm::stepsToJ1(long steps) {
  return static_cast<float>(steps) / Config::J1_STEPS_PER_DEG;
}

float Arm::stepsToJ2(long steps) {
  return static_cast<float>(steps) / Config::J2_STEPS_PER_DEG;
}

bool Arm::readEndstop(uint8_t pin) {
  const int level = digitalRead(pin);
  return Config::ENDSTOP_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
}

bool Arm::isJ1EndstopHit() const { return readEndstop(Config::J1_ENDSTOP); }
bool Arm::isJ2EndstopHit() const { return readEndstop(Config::J2_ENDSTOP); }

void Arm::begin(PollFn pollFn) {
  pollFn_ = pollFn;

  pinMode(Config::J1_ENDSTOP, INPUT_PULLUP);
  pinMode(Config::J2_ENDSTOP, INPUT_PULLUP);

  pinMode(Config::DRIVER_EN, OUTPUT);
  setEnabled(true);

  j1_.enableOutputs();
  j2_.enableOutputs();
  j1_.setMinPulseWidth(3);
  j2_.setMinPulseWidth(3);
  j1_.setPinsInverted(Config::J1_INVERT_DIR, false, false);
  j2_.setPinsInverted(Config::J2_INVERT_DIR, false, false);

  pen_.setPeriodHertz(50);
  pen_.attach(Config::PEN_SERVO, 500, 2500);
  pen_.writeMicroseconds(Config::PEN_UP_US);
  penDown_ = false;

  setZero(0.0f, 0.0f);
  homed_ = false;
}

void Arm::setEnabled(bool enabled) {
  motorsEnabled_ = enabled;
  digitalWrite(Config::DRIVER_EN, enabled ? LOW : HIGH);
  if (!enabled) {
    homed_ = false;
  }
}

bool Arm::setZero(float j1Deg, float j2Deg) {
  if (!Kinematics::jointsInLimits({j1Deg, j2Deg})) return false;
  j1_.setCurrentPosition(j1ToSteps(j1Deg));
  j2_.setCurrentPosition(j2ToSteps(j2Deg));
  homed_ = true;
  return true;
}

void Arm::setPen(bool down) {
  if (down && stopRequested_) return;
  const bool changed = (penDown_ != down);
  penDown_ = down;
  pen_.writeMicroseconds(down ? Config::PEN_DOWN_US : Config::PEN_UP_US);
  if (changed) {
    waitMs(Config::PEN_SETTLE_MS);
  }
}

Joints Arm::currentJoints() const {
  return {
    stepsToJ1(const_cast<AccelStepper&>(j1_).currentPosition()),
    stepsToJ2(const_cast<AccelStepper&>(j2_).currentPosition())
  };
}

Vec2 Arm::currentPos() const {
  return Kinematics::forward(currentJoints());
}

void Arm::requestStop() {
  stopRequested_ = true;
  penDown_ = false;
  pen_.writeMicroseconds(Config::PEN_UP_US);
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
  j1_.setCurrentPosition(j1_.currentPosition());
  j2_.setCurrentPosition(j2_.currentPosition());
}

void Arm::haltSteppers() {
  j1_.stop();
  j2_.stop();
  const uint32_t start = millis();
  while ((j1_.isRunning() || j2_.isRunning()) && (millis() - start < 1000)) {
    j1_.run();
    j2_.run();
  }
  resetSteppersToCurrent();
}

bool Arm::homeAxis(AccelStepper& stepper, float stepsPerDeg, uint8_t endstopPin,
                   int8_t homeDir, float homeAngleDeg) {
  if (!motorsEnabled_ || stopRequested_) return false;
  const float dir = (homeDir >= 0) ? 1.0f : -1.0f;

  const float fastSpeed = Config::HOME_SPEED_DEG_S * stepsPerDeg;
  const float slowSpeed = Config::HOME_SLOW_DEG_S * stepsPerDeg;
  const float accel     = Config::JOINT_ACCEL_DEG_S2 * stepsPerDeg;

  stepper.setMaxSpeed(fastSpeed);
  stepper.setAcceleration(accel);

  auto runUntil = [&](float speed, bool wantHit, uint32_t timeoutMs) -> bool {
    stepper.setSpeed(speed);
    const uint32_t start = millis();
    uint32_t lastPoll = start;
    uint8_t confirm = 0;
    while (millis() - start < timeoutMs) {
      stepper.runSpeed();
      if (readEndstop(endstopPin) == wantHit) {
        if (++confirm >= 3) return true;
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
  };

  auto moveRelativeDeg = [&](float deg, float speed) -> bool {
    const long delta = lroundf(deg * stepsPerDeg);
    stepper.setMaxSpeed(speed);
    stepper.setAcceleration(accel);
    stepper.move(delta);
    uint32_t lastPoll = millis();
    while (stepper.distanceToGo() != 0) {
      stepper.run();
      if (millis() - lastPoll >= 15) {
        lastPoll = millis();
        pump();
        if (stopRequested_) {
          haltSteppers();
          return false;
        }
      }
    }
    return true;
  };

  // If already resting on the endstop, back off until released first
  if (readEndstop(endstopPin)) {
    if (!runUntil(-dir * fastSpeed, false, Config::HOME_TIMEOUT_MS / 2)) {
      return false;
    }
    resetSteppersToCurrent();
    if (!moveRelativeDeg(-dir * Config::HOME_BACKOFF_DEG, fastSpeed)) {
      return false;
    }
    resetSteppersToCurrent();
  }

  // Stage 1: Fast seek to switch
  if (!runUntil(dir * fastSpeed, true, Config::HOME_TIMEOUT_MS)) {
    return false;
  }
  resetSteppersToCurrent();

  // Back off from switch
  if (!moveRelativeDeg(-dir * Config::HOME_BACKOFF_DEG, fastSpeed)) {
    return false;
  }
  resetSteppersToCurrent();

  // Stage 2: Slow precision touch-off
  if (!runUntil(dir * slowSpeed, true, Config::HOME_TIMEOUT_MS)) {
    return false;
  }
  stepper.setCurrentPosition(lroundf(homeAngleDeg * stepsPerDeg));

  // Pull slightly off switch so it isn't left pressed
  if (Config::HOME_PULLOFF_DEG > 0.0f) {
    if (!moveRelativeDeg(-dir * Config::HOME_PULLOFF_DEG, fastSpeed)) {
      return false;
    }
  }

  resetSteppersToCurrent();
  return true;
}

bool Arm::homeJ1() {
  setPen(false);
  return homeAxis(j1_, Config::J1_STEPS_PER_DEG, Config::J1_ENDSTOP,
                  Config::J1_HOME_DIR, Config::J1_HOME_ANGLE_DEG);
}

bool Arm::homeJ2() {
  setPen(false);
  return homeAxis(j2_, Config::J2_STEPS_PER_DEG, Config::J2_ENDSTOP,
                  Config::J2_HOME_DIR, Config::J2_HOME_ANGLE_DEG);
}

bool Arm::home() {
  homed_ = false;
  setPen(false);
  if (!homeJ1()) return false;
  if (!homeJ2()) return false;
  homed_ = true;
  return true;
}

bool Arm::moveJoints(const Joints& target) {
  if (!motorsEnabled_ || stopRequested_) return false;
  if (!Kinematics::jointsInLimits(target)) return false;

  const long s1 = j1ToSteps(target.j1);
  const long s2 = j2ToSteps(target.j2);
  const long d1 = labs(s1 - j1_.currentPosition());
  const long d2 = labs(s2 - j2_.currentPosition());
  if (d1 == 0 && d2 == 0) return true;

  const float maxV1 = Config::TRAVEL_SPEED_DEG_S * Config::J1_STEPS_PER_DEG;
  const float maxV2 = Config::TRAVEL_SPEED_DEG_S * Config::J2_STEPS_PER_DEG;
  const float maxA1 = Config::JOINT_ACCEL_DEG_S2 * Config::J1_STEPS_PER_DEG;
  const float maxA2 = Config::JOINT_ACCEL_DEG_S2 * Config::J2_STEPS_PER_DEG;

  // Scale non-limiting axis so both joints accelerate and finish together
  const float rv = fmaxf(d1 / maxV1, d2 / maxV2);
  const float ra = fmaxf(d1 / maxA1, d2 / maxA2);

  j1_.setMaxSpeed(d1 > 0 ? fmaxf(1.0f, d1 / rv) : maxV1);
  j2_.setMaxSpeed(d2 > 0 ? fmaxf(1.0f, d2 / rv) : maxV2);
  j1_.setAcceleration(d1 > 0 ? fmaxf(1.0f, d1 / ra) : maxA1);
  j2_.setAcceleration(d2 > 0 ? fmaxf(1.0f, d2 / ra) : maxA2);

  j1_.moveTo(s1);
  j2_.moveTo(s2);

  uint32_t lastPoll = millis();
  while (j1_.distanceToGo() != 0 || j2_.distanceToGo() != 0) {
    j1_.run();
    j2_.run();
    if (millis() - lastPoll >= 15) {
      lastPoll = millis();
      pump();
      if (stopRequested_) {
        haltSteppers();
        return false;
      }
    }
  }

  return true;
}

bool Arm::travelTo(const Vec2& target) {
  Joints jTarget{};
  if (!Kinematics::inverse(target, jTarget)) return false;
  setPen(false);
  return moveJoints(jTarget);
}

bool Arm::drawTo(const Vec2& target) {
  if (!motorsEnabled_ || stopRequested_) return false;
  if (!Kinematics::isSegmentReachable(currentPos(), target)) return false;
  setPen(true);
  if (stopRequested_) return false;
  return lineTo(target);
}

bool Arm::lineTo(const Vec2& target) {
  if (!motorsEnabled_ || stopRequested_) return false;

  const Vec2 start = currentPos();
  if (!Kinematics::isSegmentReachable(start, target)) return false;

  const float dx   = target.x - start.x;
  const float dy   = target.y - start.y;
  const float dist = hypotf(dx, dy);
  if (dist < 1e-3f) return true;

  const int segments = (dist < Config::SEGMENT_MM)
                           ? 1
                           : static_cast<int>(ceilf(dist / Config::SEGMENT_MM));
  const float segDist = dist / static_cast<float>(segments);

  const float maxV1 = Config::TRAVEL_SPEED_DEG_S * Config::J1_STEPS_PER_DEG;
  const float maxV2 = Config::TRAVEL_SPEED_DEG_S * Config::J2_STEPS_PER_DEG;
  j1_.setMaxSpeed(maxV1);
  j2_.setMaxSpeed(maxV2);

  uint32_t lastPoll = millis();

  for (int i = 1; i <= segments; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(segments);
    Joints jTarget{};
    if (!Kinematics::inverse({start.x + dx * t, start.y + dy * t}, jTarget)) {
      resetSteppersToCurrent();
      return false;
    }

    const long s1 = j1ToSteps(jTarget.j1);
    const long s2 = j2ToSteps(jTarget.j2);
    const long d1 = s1 - j1_.currentPosition();
    const long d2 = s2 - j2_.currentPosition();
    if (d1 == 0 && d2 == 0) continue;

    float segTime = segDist / Config::DRAW_SPEED_MM_S;
    const float minT1 = fabsf(static_cast<float>(d1)) / maxV1;
    const float minT2 = fabsf(static_cast<float>(d2)) / maxV2;
    if (minT1 > segTime) segTime = minT1;
    if (minT2 > segTime) segTime = minT2;

    if (d1 != 0) {
      float v1 = static_cast<float>(d1) / segTime;
      if (fabsf(v1) < 1.0f) v1 = (d1 > 0) ? 1.0f : -1.0f;
      j1_.moveTo(s1);
      j1_.setSpeed(v1);
    }
    if (d2 != 0) {
      float v2 = static_cast<float>(d2) / segTime;
      if (fabsf(v2) < 1.0f) v2 = (d2 > 0) ? 1.0f : -1.0f;
      j2_.moveTo(s2);
      j2_.setSpeed(v2);
    }

    while (j1_.distanceToGo() != 0 || j2_.distanceToGo() != 0) {
      if (j1_.distanceToGo() != 0) j1_.runSpeed();
      if (j2_.distanceToGo() != 0) j2_.runSpeed();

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

  // Validate all strokes are inside the reachable workspace before putting pen down
  {
    float cx = 0.0f;
    float cy = 0.0f;
    for (const char* p = text; *p; ++p) {
      if (*p == '\n') {
        cx = 0.0f;
        cy -= StrokeFont::LINE_ADVANCE;
        continue;
      }
      if (*p == ' ') {
        cx += StrokeFont::CHAR_ADVANCE;
        continue;
      }
      const uint8_t* glyph = StrokeFont::lookup(*p);
      if (!glyph) {
        cx += StrokeFont::CHAR_ADVANCE;
        continue;
      }

      bool hasPrev = false;
      Vec2 prev{};
      for (int i = 0; glyph[i] != StrokeFont::END_GLYPH; ++i) {
        if (glyph[i] == StrokeFont::PEN_UP) {
          hasPrev = false;
          continue;
        }
        const Vec2 pt = toWorld(cx + StrokeFont::pointX(glyph[i]),
                                cy + StrokeFont::pointY(glyph[i]));
        Joints j{};
        if (!Kinematics::inverse(pt, j)) return false;
        if (hasPrev && !Kinematics::isSegmentReachable(prev, pt)) return false;
        prev = pt;
        hasPrev = true;
      }
      cx += StrokeFont::CHAR_ADVANCE;
    }
  }

  // Execute strokes
  float cx = 0.0f;
  float cy = 0.0f;
  for (const char* p = text; *p && !stopRequested_; ++p) {
    if (*p == '\n') {
      cx = 0.0f;
      cy -= StrokeFont::LINE_ADVANCE;
      continue;
    }
    if (*p == ' ') {
      cx += StrokeFont::CHAR_ADVANCE;
      continue;
    }

    const uint8_t* glyph = StrokeFont::lookup(*p);
    if (!glyph) {
      cx += StrokeFont::CHAR_ADVANCE;
      continue;
    }

    bool penUpNext = true;
    for (int i = 0; glyph[i] != StrokeFont::END_GLYPH; ++i) {
      if (stopRequested_) break;
      if (glyph[i] == StrokeFont::PEN_UP) {
        penUpNext = true;
        continue;
      }

      const Vec2 pt = toWorld(cx + StrokeFont::pointX(glyph[i]),
                              cy + StrokeFont::pointY(glyph[i]));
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

    cx += StrokeFont::CHAR_ADVANCE;
  }

  setPen(false);
  return !stopRequested_;
}
