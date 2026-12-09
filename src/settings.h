#pragma once

#include <Arduino.h>
#if defined(ESP32)
#include <Preferences.h>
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
#endif
  }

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
