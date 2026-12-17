#pragma once

#include <Arduino.h>
#if defined(ESP32)
#include <Preferences.h>
#elif defined(__AVR__)
#include <EEPROM.h>
#include <stddef.h>
#endif
#include "config.h"

struct RuntimeSettings {
#if defined(ESP32)
  String   wifiSsid;
  String   wifiPass;
#endif
  int      penUpUs         = Config::PEN_UP_US;
  int      penDownUs       = Config::PEN_DOWN_US;
  uint16_t penSettleMs     = Config::PEN_SETTLE_MS;
  float    drawSpeedMmS    = Config::DRAW_SPEED_MM_S;
  float    travelSpeedDegS = Config::TRAVEL_SPEED_DEG_S;
  bool     autoHome        = true;
  bool     parkAfter       = false;

  // Editable arm geometry & drive settings (saved to NVS flash)
  float    link1Mm         = Config::LINK1_MM;
  float    link2Mm         = Config::LINK2_MM;
  float    j1MinDeg        = Config::J1_MIN_DEG;
  float    j1MaxDeg        = Config::J1_MAX_DEG;
  float    j2MinDeg        = Config::J2_MIN_DEG;
  float    j2MaxDeg        = Config::J2_MAX_DEG;
  float    j1HomeDeg       = Config::J1_HOME_ANGLE_DEG;
  float    j2HomeDeg       = Config::J2_HOME_ANGLE_DEG;
  uint8_t  m1Teeth         = 19;
  uint8_t  m2Teeth         = 19;
  uint8_t  microsteps      = static_cast<uint8_t>(Config::MICROSTEPS);
  bool     m1InvertDir     = Config::M1_INVERT_DIR;
  bool     m2InvertDir     = Config::M2_INVERT_DIR;

  void clamp() {
    if (penUpUs < 500) penUpUs = 500;
    if (penUpUs > 2500) penUpUs = 2500;
    if (penDownUs < 500) penDownUs = 500;
    if (penDownUs > 2500) penDownUs = 2500;
    if (penSettleMs < 20) penSettleMs = 20;
    if (penSettleMs > 1500) penSettleMs = 1500;
    if (drawSpeedMmS < 5.0f) drawSpeedMmS = 5.0f;
    if (drawSpeedMmS > 150.0f) drawSpeedMmS = 150.0f;
    if (travelSpeedDegS < 10.0f) travelSpeedDegS = 10.0f;
    if (travelSpeedDegS > 180.0f) travelSpeedDegS = 180.0f;

    if (link1Mm < 50.0f) link1Mm = 50.0f;
    if (link1Mm > 1000.0f) link1Mm = 1000.0f;
    if (link2Mm < 50.0f) link2Mm = 50.0f;
    if (link2Mm > 1000.0f) link2Mm = 1000.0f;

    if (j1MinDeg < -180.0f) j1MinDeg = -180.0f;
    if (j1MaxDeg > 180.0f) j1MaxDeg = 180.0f;
    if (j1MinDeg >= j1MaxDeg - 5.0f) {
      j1MinDeg = Config::J1_MIN_DEG;
      j1MaxDeg = Config::J1_MAX_DEG;
    }
    if (j2MinDeg < -180.0f) j2MinDeg = -180.0f;
    if (j2MaxDeg > 180.0f) j2MaxDeg = 180.0f;
    if (j2MinDeg >= j2MaxDeg - 5.0f) {
      j2MinDeg = Config::J2_MIN_DEG;
      j2MaxDeg = Config::J2_MAX_DEG;
    }
    if (j1HomeDeg < j1MinDeg) j1HomeDeg = j1MinDeg;
    if (j1HomeDeg > j1MaxDeg) j1HomeDeg = j1MaxDeg;
    if (j2HomeDeg < j2MinDeg) j2HomeDeg = j2MinDeg;
    if (j2HomeDeg > j2MaxDeg) j2HomeDeg = j2MaxDeg;

    if (m1Teeth < 8) m1Teeth = 8;
    if (m1Teeth > 60) m1Teeth = 60;
    if (m2Teeth < 8) m2Teeth = 8;
    if (m2Teeth > 60) m2Teeth = 60;
    if (microsteps != 1 && microsteps != 2 && microsteps != 4 &&
        microsteps != 8 && microsteps != 16 && microsteps != 32) {
      microsteps = static_cast<uint8_t>(Config::MICROSTEPS);
    }
  }

  void load() {
#if defined(ESP32)
    Preferences prefs;
    prefs.begin("penwriter", true);
    wifiSsid        = prefs.getString("ssid", Config::WIFI_SSID);
    wifiPass        = prefs.getString("pass", Config::WIFI_PASS);
    penUpUs         = prefs.getInt("penUp", Config::PEN_UP_US);
    penDownUs       = prefs.getInt("penDown", Config::PEN_DOWN_US);
    penSettleMs     = prefs.getUShort("penSet", Config::PEN_SETTLE_MS);
    drawSpeedMmS    = prefs.getFloat("drawSpd", Config::DRAW_SPEED_MM_S);
    travelSpeedDegS = prefs.getFloat("travSpd", Config::TRAVEL_SPEED_DEG_S);
    autoHome        = prefs.getBool("autoHome", true);
    parkAfter       = prefs.getBool("parkAfter", false);

    link1Mm         = prefs.getFloat("l1Mm", Config::LINK1_MM);
    link2Mm         = prefs.getFloat("l2Mm", Config::LINK2_MM);
    j1MinDeg        = prefs.getFloat("j1Min", Config::J1_MIN_DEG);
    j1MaxDeg        = prefs.getFloat("j1Max", Config::J1_MAX_DEG);
    j2MinDeg        = prefs.getFloat("j2Min", Config::J2_MIN_DEG);
    j2MaxDeg        = prefs.getFloat("j2Max", Config::J2_MAX_DEG);
    j1HomeDeg       = prefs.getFloat("j1Home", Config::J1_HOME_ANGLE_DEG);
    j2HomeDeg       = prefs.getFloat("j2Home", Config::J2_HOME_ANGLE_DEG);
    m1Teeth         = prefs.getUChar("m1T", 19);
    m2Teeth         = prefs.getUChar("m2T", 19);
    microsteps      = prefs.getUChar("mstep", static_cast<uint8_t>(Config::MICROSTEPS));
    m1InvertDir     = prefs.getBool("m1Inv", Config::M1_INVERT_DIR);
    m2InvertDir     = prefs.getBool("m2Inv", Config::M2_INVERT_DIR);
    prefs.end();
#elif defined(__AVR__)
    EepromBlob blob{};
    EEPROM.get(0, blob);
    if (blob.magic == kEepromMagic &&
        (blob.version == kEepromVersion || blob.version == 1) &&
        blob.checksum == computeChecksum(blob)) {
      penUpUs         = blob.penUpUs;
      penDownUs       = blob.penDownUs;
      penSettleMs     = blob.penSettleMs;
      drawSpeedMmS    = blob.drawSpeedMmS;
      travelSpeedDegS = blob.travelSpeedDegS;
      autoHome        = (blob.autoHome != 0);
      parkAfter       = (blob.parkAfter != 0);
      link1Mm         = blob.link1Mm;
      link2Mm         = blob.link2Mm;
      j1MinDeg        = blob.j1MinDeg;
      j1MaxDeg        = blob.j1MaxDeg;
      j2MinDeg        = blob.j2MinDeg;
      j2MaxDeg        = blob.j2MaxDeg;
      j1HomeDeg       = blob.j1HomeDeg;
      j2HomeDeg       = blob.j2HomeDeg;
      m1Teeth         = blob.m1Teeth;
      m2Teeth         = blob.m2Teeth;
      microsteps      = blob.microsteps;
      if (blob.version == kEepromVersion) {
        m1InvertDir   = (blob.m1InvertDir != 0);
        m2InvertDir   = (blob.m2InvertDir != 0);
      } else {
        // Migrate v1 EEPROM: apply new default motor direction polarity while keeping other settings
        m1InvertDir   = Config::M1_INVERT_DIR;
        m2InvertDir   = Config::M2_INVERT_DIR;
        saveMotionAndPen();
      }
    }
#endif
    clamp();
  }

  void saveMotionAndPen() {
    clamp();
#if defined(ESP32)
    Preferences prefs;
    prefs.begin("penwriter", false);
    prefs.putInt("penUp", penUpUs);
    prefs.putInt("penDown", penDownUs);
    prefs.putUShort("penSet", penSettleMs);
    prefs.putFloat("drawSpd", drawSpeedMmS);
    prefs.putFloat("travSpd", travelSpeedDegS);
    prefs.putBool("autoHome", autoHome);
    prefs.putBool("parkAfter", parkAfter);

    prefs.putFloat("l1Mm", link1Mm);
    prefs.putFloat("l2Mm", link2Mm);
    prefs.putFloat("j1Min", j1MinDeg);
    prefs.putFloat("j1Max", j1MaxDeg);
    prefs.putFloat("j2Min", j2MinDeg);
    prefs.putFloat("j2Max", j2MaxDeg);
    prefs.putFloat("j1Home", j1HomeDeg);
    prefs.putFloat("j2Home", j2HomeDeg);
    prefs.putUChar("m1T", m1Teeth);
    prefs.putUChar("m2T", m2Teeth);
    prefs.putUChar("mstep", microsteps);
    prefs.putBool("m1Inv", m1InvertDir);
    prefs.putBool("m2Inv", m2InvertDir);
    prefs.end();
#elif defined(__AVR__)
    EepromBlob blob{};
    blob.magic           = kEepromMagic;
    blob.version         = kEepromVersion;
    blob.reserved        = 0;
    blob.penUpUs         = static_cast<int16_t>(penUpUs);
    blob.penDownUs       = static_cast<int16_t>(penDownUs);
    blob.penSettleMs     = penSettleMs;
    blob.drawSpeedMmS    = drawSpeedMmS;
    blob.travelSpeedDegS = travelSpeedDegS;
    blob.autoHome        = autoHome ? 1 : 0;
    blob.parkAfter       = parkAfter ? 1 : 0;
    blob.link1Mm         = link1Mm;
    blob.link2Mm         = link2Mm;
    blob.j1MinDeg        = j1MinDeg;
    blob.j1MaxDeg        = j1MaxDeg;
    blob.j2MinDeg        = j2MinDeg;
    blob.j2MaxDeg        = j2MaxDeg;
    blob.j1HomeDeg       = j1HomeDeg;
    blob.j2HomeDeg       = j2HomeDeg;
    blob.m1Teeth         = m1Teeth;
    blob.m2Teeth         = m2Teeth;
    blob.microsteps      = microsteps;
    blob.m1InvertDir     = m1InvertDir ? 1 : 0;
    blob.m2InvertDir     = m2InvertDir ? 1 : 0;
    blob.checksum        = computeChecksum(blob);
    EEPROM.put(0, blob);
#endif
  }

#if defined(__AVR__)
 private:
  static constexpr uint32_t kEepromMagic   = 0x50573134UL;  // "PW14"
  static constexpr uint16_t kEepromVersion = 2;

  struct EepromBlob {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int16_t  penUpUs;
    int16_t  penDownUs;
    uint16_t penSettleMs;
    float    drawSpeedMmS;
    float    travelSpeedDegS;
    uint8_t  autoHome;
    uint8_t  parkAfter;
    float    link1Mm;
    float    link2Mm;
    float    j1MinDeg;
    float    j1MaxDeg;
    float    j2MinDeg;
    float    j2MaxDeg;
    float    j1HomeDeg;
    float    j2HomeDeg;
    uint8_t  m1Teeth;
    uint8_t  m2Teeth;
    uint8_t  microsteps;
    uint8_t  m1InvertDir;
    uint8_t  m2InvertDir;
    uint32_t checksum;
  };

  static uint32_t computeChecksum(const EepromBlob& blob) {
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&blob);
    const size_t   len   = offsetof(EepromBlob, checksum);
    uint32_t hash = 2166136261UL;
    for (size_t i = 0; i < len; ++i) {
      hash ^= bytes[i];
      hash *= 16777619UL;
    }
    return hash;
  }
 public:
#endif

#if defined(ESP32)
  void saveWiFi(const String& ssid, const String& pass) {
    wifiSsid = ssid;
    wifiPass = pass;
    Preferences prefs;
    prefs.begin("penwriter", false);
    prefs.putString("ssid", wifiSsid);
    prefs.putString("pass", wifiPass);
    prefs.end();
  }

  void clearWiFi() {
    wifiSsid = "";
    wifiPass = "";
    Preferences prefs;
    prefs.begin("penwriter", false);
    prefs.remove("ssid");
    prefs.remove("pass");
    prefs.end();
  }
#endif
};
