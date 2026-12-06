#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include "config.h"

struct RuntimeSettings {
  String   wifiSsid;
  String   wifiPass;
  int      penUpUs         = Config::PEN_UP_US;
  int      penDownUs       = Config::PEN_DOWN_US;
  uint16_t penSettleMs     = Config::PEN_SETTLE_MS;
  float    drawSpeedMmS    = Config::DRAW_SPEED_MM_S;
  float    travelSpeedDegS = Config::TRAVEL_SPEED_DEG_S;
  bool     autoHome        = true;
  bool     parkAfter       = false;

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
  }

  void load() {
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
    prefs.end();
    clamp();
  }

  void saveMotionAndPen() {
    clamp();
    Preferences prefs;
    prefs.begin("penwriter", false);
    prefs.putInt("penUp", penUpUs);
    prefs.putInt("penDown", penDownUs);
    prefs.putUShort("penSet", penSettleMs);
    prefs.putFloat("drawSpd", drawSpeedMmS);
    prefs.putFloat("travSpd", travelSpeedDegS);
    prefs.putBool("autoHome", autoHome);
    prefs.putBool("parkAfter", parkAfter);
    prefs.end();
  }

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
};
