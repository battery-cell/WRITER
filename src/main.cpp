#include <Arduino.h>
#if defined(ESP32)
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <WiFi.h>
#elif defined(ARDUINO_ARCH_LPC176X)
#include <CDCSerial.h>
#include <usb/cdcuser.h>
#include <usb/usbhw.h>
#endif
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include "arm.h"
#include "config.h"
#include "kinematics.h"
#include "settings.h"
#if defined(ESP32)
#include "web_ui.h"
#endif

namespace {

Arm             arm;
RuntimeSettings settings;

#if defined(ESP32)
WebServer server(80);
DNSServer dnsServer;
bool      apMode          = false;
String    activeIp        = "0.0.0.0";
String    activeSsid      = "";
uint32_t  pendingRebootAt = 0;
#endif

struct Job {
  enum class Type : uint8_t {
    None,
    HomeAll,
    HomeJ1,
    HomeJ2,
    Park,
    Travel,
    DrawLine,
    Joints,
    Pen,
    WriteText,
    DrawPaths
  };
  Type                           type      = Type::None;
  float                          a         = 0.0f;
  float                          b         = 0.0f;
  float                          height    = Config::DEFAULT_CHAR_HEIGHT;
  float                          angle     = 0.0f;
  bool                           flag      = false;
  bool                           autoHome  = false;
  bool                           parkAfter = false;
  std::string                    text;
  std::vector<std::vector<Vec2>> paths;
};

Job         pendingJob;
bool        busy = false;
std::string lastMessage = "Ready";

// Staging buffer for incremental serial polyline upload (PATH BEGIN/POLY/PTS/RUN)
std::vector<std::vector<Vec2>> stagedPaths;
size_t                         stagedPointCount = 0;

#if defined(ESP32)
constexpr size_t SERIAL_BUF_SIZE = 512;
#else
constexpr size_t SERIAL_BUF_SIZE = 384;
#endif
char   serialBuf[SERIAL_BUF_SIZE];
size_t serialLen = 0;

// ================= HOST SERIAL ABSTRACTION =================
// ESP32 uses UART0 USB-Serial bridge (`Serial`).
// BIGTREETECH SKR V1.4 (LPC1768/1769) uses native USB CDC (`UsbSerial`).

void serialWriteRaw(const char* data, size_t len) {
  if (!data || len == 0) return;
#if defined(ARDUINO_ARCH_LPC176X)
  if (!UsbSerial) return;
  size_t offset = 0;
  while (offset < len && UsbSerial) {
    const size_t chunk = (len - offset > 64) ? 64 : (len - offset);
    UsbSerial.write(const_cast<char*>(data + offset), chunk);
    UsbSerial.flushTX();
    offset += chunk;
  }
#else
  Serial.write(reinterpret_cast<const uint8_t*>(data), len);
#endif
}

void serialPrint(const char* s) {
  if (!s) return;
  serialWriteRaw(s, strlen(s));
}

void serialPrintln(const char* s) {
  serialPrint(s);
  serialWriteRaw("\n", 1);
}

void serialPrintf(const char* fmt, ...) {
  char buf[512];
  va_list args;
  va_start(args, fmt);
  const int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n <= 0) return;
  const size_t len = (static_cast<size_t>(n) < sizeof(buf))
                         ? static_cast<size_t>(n)
                         : (sizeof(buf) - 1);
  serialWriteRaw(buf, len);
}

size_t serialAvailable() {
#if defined(ARDUINO_ARCH_LPC176X)
  return UsbSerial.available();
#else
  return static_cast<size_t>(Serial.available());
#endif
}

int serialReadByte() {
#if defined(ARDUINO_ARCH_LPC176X)
  return UsbSerial.read();
#else
  return Serial.read();
#endif
}

// ================= PARSING HELPERS =================
// Avoid sscanf("%f") so float parsing works reliably under newlib-nano on LPC176x.

const char* skipSpaces(const char* p) {
  while (p && *p && isspace(static_cast<unsigned char>(*p))) ++p;
  return p;
}

bool parseFloatToken(const char*& p, float& out) {
  p = skipSpaces(p);
  if (!p || !*p) return false;
  char* end = nullptr;
  const float v = strtof(p, &end);
  if (end == p || !isfinite(v)) return false;
  p = end;
  out = v;
  return true;
}

bool parseIntToken(const char*& p, int& out) {
  p = skipSpaces(p);
  if (!p || !*p) return false;
  char* end = nullptr;
  const long v = strtol(p, &end, 10);
  if (end == p) return false;
  p = end;
  out = static_cast<int>(v);
  return true;
}

std::string unescapeText(const char* raw) {
  std::string out;
  if (!raw) return out;
  for (const char* p = raw; *p; ++p) {
    if (*p == '\\' && *(p + 1) != '\0') {
      ++p;
      if (*p == 'n') {
        out += '\n';
      } else if (*p == 'r') {
        out += '\r';
      } else if (*p == 't') {
        out += '\t';
      } else {
        out += *p;
      }
    } else {
      out += *p;
    }
  }
  return out;
}

std::string escapeJsonStr(const char* s) {
  std::string out;
  if (!s) return out;
  const size_t len = strlen(s);
  out.reserve(len + 8);
  for (size_t i = 0; i < len; ++i) {
    const char c = s[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (static_cast<unsigned char>(c) >= 0x20) {
      out += c;
    }
  }
  return out;
}

std::string escapeJson(const std::string& s) {
  return escapeJsonStr(s.c_str());
}

#if defined(ESP32)
String escapeJson(const String& s) {
  return String(escapeJsonStr(s.c_str()).c_str());
}
#endif

void applySettingsToArm() {
  Kinematics::Geometry& g = Kinematics::geometry();
  g.link1Mm  = settings.link1Mm;
  g.link2Mm  = settings.link2Mm;
  g.j1MinDeg = settings.j1MinDeg;
  g.j1MaxDeg = settings.j1MaxDeg;
  g.j2MinDeg = settings.j2MinDeg;
  g.j2MaxDeg = settings.j2MaxDeg;

  arm.setPenConfig(settings.penUpUs, settings.penDownUs, settings.penSettleMs);
  arm.setSpeedConfig(settings.drawSpeedMmS, settings.travelSpeedDegS);
  arm.setMechanicsConfig(settings.m1Teeth, settings.m2Teeth, settings.microsteps,
                         settings.j1HomeDeg, settings.j2HomeDeg,
                         settings.m1InvertDir, settings.m2InvertDir);
}

int formatStatusJson(char* buf, size_t bufSize) {
  const Joints j = arm.currentJoints();
  const Vec2   p = arm.currentPos();
#if defined(ESP32)
  const char* wifiModeStr = apMode ? "AP" : "STA";
  const std::string ipEsc   = escapeJsonStr(activeIp.c_str());
  const std::string ssidEsc = escapeJsonStr(activeSsid.c_str());
  const char* hostStr       = Config::MDNS_HOSTNAME;
#else
  const char* wifiModeStr = "USB";
  const std::string ipEsc   = "USB";
  const std::string ssidEsc = Config::BOARD_NAME;
  const char* hostStr       = "usb-serial";
#endif
  return snprintf(
      buf, bufSize,
      "{\"x\":%.2f,\"y\":%.2f,\"j1\":%.2f,\"j2\":%.2f,"
      "\"pen\":%d,\"enabled\":%d,\"homed\":%d,\"sw1\":%d,\"sw2\":%d,"
      "\"busy\":%d,\"progDone\":%u,\"progTotal\":%u,"
      "\"board\":\"%s\",\"wifiMode\":\"%s\",\"ip\":\"%s\",\"ssid\":\"%s\",\"host\":\"%s\","
      "\"msg\":\"%s\"}",
      p.x, p.y, j.j1, j.j2,
      arm.isPenDown() ? 1 : 0,
      arm.isEnabled() ? 1 : 0,
      arm.isHomed() ? 1 : 0,
      arm.isJ1EndstopHit() ? 1 : 0,
      arm.isJ2EndstopHit() ? 1 : 0,
      busy ? 1 : 0,
      static_cast<unsigned>(arm.progressDone()),
      static_cast<unsigned>(arm.progressTotal()),
      Config::BOARD_NAME,
      wifiModeStr,
      ipEsc.c_str(),
      ssidEsc.c_str(),
      hostStr,
      escapeJson(lastMessage).c_str());
}

int formatConfigJson(char* buf, size_t bufSize) {
  return snprintf(
      buf, bufSize,
      "{\"penUpUs\":%d,\"penDownUs\":%d,\"penSettleMs\":%u,"
      "\"drawSpeed\":%.1f,\"travelSpeed\":%.1f,"
      "\"autoHome\":%d,\"parkAfter\":%d,"
      "\"l1\":%.1f,\"l2\":%.1f,"
      "\"j1Min\":%.1f,\"j1Max\":%.1f,\"j2Min\":%.1f,\"j2Max\":%.1f,"
      "\"j1Home\":%.1f,\"j2Home\":%.1f,"
      "\"m1Teeth\":%u,\"m2Teeth\":%u,\"microsteps\":%u,"
      "\"m1Inv\":%d,\"m2Inv\":%d}",
      settings.penUpUs,
      settings.penDownUs,
      static_cast<unsigned>(settings.penSettleMs),
      settings.drawSpeedMmS,
      settings.travelSpeedDegS,
      settings.autoHome ? 1 : 0,
      settings.parkAfter ? 1 : 0,
      settings.link1Mm,
      settings.link2Mm,
      settings.j1MinDeg,
      settings.j1MaxDeg,
      settings.j2MinDeg,
      settings.j2MaxDeg,
      settings.j1HomeDeg,
      settings.j2HomeDeg,
      static_cast<unsigned>(settings.m1Teeth),
      static_cast<unsigned>(settings.m2Teeth),
      static_cast<unsigned>(settings.microsteps),
      settings.m1InvertDir ? 1 : 0,
      settings.m2InvertDir ? 1 : 0);
}

void printStatus() {
  const Joints j = arm.currentJoints();
  const Vec2   p = arm.currentPos();
#if defined(ESP32)
  const char* ipStr = activeIp.c_str();
#else
  const char* ipStr = "USB";
#endif
  serialPrintf(
      "XY=(%.2f, %.2f) J1=%.2f J2=%.2f PEN=%s MOTORS=%s HOMED=%d SW1=%d SW2=%d STATE=%s BOARD=%s IP=%s MSG=%s\n",
      p.x, p.y, j.j1, j.j2,
      arm.isPenDown() ? "DOWN" : "UP",
      arm.isEnabled() ? "ON" : "OFF",
      arm.isHomed() ? 1 : 0,
      arm.isJ1EndstopHit() ? 1 : 0,
      arm.isJ2EndstopHit() ? 1 : 0,
      busy ? "BUSY" : "IDLE",
      Config::BOARD_NAME,
      ipStr,
      lastMessage.c_str());
}

void printStatusJson() {
  char buf[448];
  formatStatusJson(buf, sizeof(buf));
  serialPrint("JSON:");
  serialPrintln(buf);
}

void printConfigJson() {
  char buf[448];
  formatConfigJson(buf, sizeof(buf));
  serialPrint("JSON:");
  serialPrintln(buf);
}

void printHelp() {
  serialPrintln("Commands:");
  serialPrintln("  PING                                  Check connection (replies PONG)");
  serialPrintln("  BOARD                                 Show firmware target board");
  serialPrintln("  HOME [J1|J2]                          Home J1 & J2 (or one joint) (G28)");
  serialPrintln("  PARK                                  Lift pen and move arm to park pose");
  serialPrintln("  WRITE <x> <y> <h> <text>              Write text at (x,y), char height h (mm)");
  serialPrintln("  WRITEEX <x> <y> <h> <a> <ah> <pk> <t> Write text with angle, autoHome, parkAfter");
  serialPrintln("  TEXT <text>                           Write text at default position/height");
  serialPrintln("  MOVE <x> <y>                          Pen up + move to (x,y)");
  serialPrintln("  LINE <x> <y>                          Pen down + draw straight line to (x,y)");
  serialPrintln("  JOG <dx> <dy>                         Pen up + relative move (dx,dy)");
  serialPrintln("  JOINTS <j1> <j2>                      Move J1 and J2 directly (deg)");
  serialPrintln("  PEN UP|DOWN | PENTEST <us>            Raise/lower pen or test raw servo pulse");
  serialPrintln("  PATH BEGIN|POLY|PT|PTS|RUN|CLEAR      Upload and draw multi-stroke polylines");
  serialPrintln("  ZERO [j1 j2]                          Set current pose as (-90,0) or (j1,j2)");
  serialPrintln("  GEOM [l1 l2]                          Show or set link lengths L1 L2 (mm)");
  serialPrintln("  CONFIG [JSON] | CONFIG SET k=v ...    Read or update runtime settings");
  serialPrintln("  ENABLE | DISABLE                      Enable or release stepper drivers (M17/M18)");
#if defined(ESP32)
  serialPrintln("  WIFI <ssid> <pass> | WIFI CLEAR | IP  Configure or inspect Wi-Fi");
#endif
  serialPrintln("  G0/G1 X.. Y.. / G28 / M3 / M5         Basic G-code support");
  serialPrintln("  STATUS [JSON] | STOP | HELP");
}

bool queueJob(Job&& job, const char* label) {
  if (busy || pendingJob.type != Job::Type::None) return false;
  pendingJob  = std::move(job);
  lastMessage = label;
  return true;
}

void triggerStop() {
  arm.requestStop();
  pendingJob.type = Job::Type::None;
  pendingJob.paths.clear();
  lastMessage     = "Stopped";
}

bool parseGCodeCoord(const char* s, char axis, float& out) {
  const char upper = static_cast<char>(toupper(static_cast<unsigned char>(axis)));
  for (const char* p = s; *p; ++p) {
    if (toupper(static_cast<unsigned char>(*p)) == upper &&
        (p == s || isspace(static_cast<unsigned char>(*(p - 1))))) {
      char* end = nullptr;
      const float val = strtof(p + 1, &end);
      if (end != p + 1 && isfinite(val)) {
        out = val;
        return true;
      }
    }
  }
  return false;
}

// Append semicolon-separated "x,y;x2,y2" points into a single polyline
bool appendPointList(const char* p, std::vector<Vec2>& poly, size_t& totalPts) {
  while (p && *p) {
    while (*p && (*p == ' ' || *p == '\t' || *p == ';')) ++p;
    if (!*p) break;

    char* endX = nullptr;
    const float x = strtof(p, &endX);
    if (endX == p || *endX != ',') return false;

    char* endY = nullptr;
    const float y = strtof(endX + 1, &endY);
    if (endY == endX + 1) return false;
    if (!isfinite(x) || !isfinite(y)) return false;

    if (totalPts + 1 > Config::MAX_PATH_POINTS) return false;
    poly.push_back({x, y});
    ++totalPts;

    p = endY;
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == ';') ++p;
  }
  return true;
}

#if defined(ESP32)
// Parse polylines formatted as: "x1,y1;x2,y2;x3,y3|x4,y4;x5,y5"
bool parsePaths(const String& raw, std::vector<std::vector<Vec2>>& out) {
  out.clear();
  const char* p = raw.c_str();
  size_t totalPts = 0;

  while (*p) {
    std::vector<Vec2> poly;
    while (*p && *p != '|') {
      while (*p && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ';')) {
        ++p;
      }
      if (!*p || *p == '|') break;

      char* endX = nullptr;
      const float x = strtof(p, &endX);
      if (endX == p || *endX != ',') return false;

      char* endY = nullptr;
      const float y = strtof(endX + 1, &endY);
      if (endY == endX + 1) return false;
      if (!isfinite(x) || !isfinite(y)) return false;

      if (++totalPts > Config::MAX_PATH_POINTS) return false;
      poly.push_back({x, y});
      p = endY;
      while (*p == ' ' || *p == '\t') ++p;
      if (*p == ';') ++p;
    }
    if (!poly.empty()) {
      out.push_back(std::move(poly));
    }
    if (*p == '|') ++p;
  }

  return !out.empty();
}
#endif

bool applyConfigPair(const char* key, const char* val) {
  if (!key || !val || !*val) return false;
  char* end = nullptr;

  if (strcasecmp(key, "penUpUs") == 0) {
    settings.penUpUs = static_cast<int>(strtol(val, &end, 10));
    return end != val;
  }
  if (strcasecmp(key, "penDownUs") == 0) {
    settings.penDownUs = static_cast<int>(strtol(val, &end, 10));
    return end != val;
  }
  if (strcasecmp(key, "penSettleMs") == 0) {
    settings.penSettleMs = static_cast<uint16_t>(strtol(val, &end, 10));
    return end != val;
  }
  if (strcasecmp(key, "drawSpeed") == 0) {
    settings.drawSpeedMmS = strtof(val, &end);
    return end != val && isfinite(settings.drawSpeedMmS);
  }
  if (strcasecmp(key, "travelSpeed") == 0) {
    settings.travelSpeedDegS = strtof(val, &end);
    return end != val && isfinite(settings.travelSpeedDegS);
  }
  if (strcasecmp(key, "autoHome") == 0) {
    settings.autoHome = (strtol(val, &end, 10) != 0);
    return end != val;
  }
  if (strcasecmp(key, "parkAfter") == 0) {
    settings.parkAfter = (strtol(val, &end, 10) != 0);
    return end != val;
  }
  if (strcasecmp(key, "l1") == 0) {
    settings.link1Mm = strtof(val, &end);
    return end != val && isfinite(settings.link1Mm);
  }
  if (strcasecmp(key, "l2") == 0) {
    settings.link2Mm = strtof(val, &end);
    return end != val && isfinite(settings.link2Mm);
  }
  if (strcasecmp(key, "j1Min") == 0) {
    settings.j1MinDeg = strtof(val, &end);
    return end != val && isfinite(settings.j1MinDeg);
  }
  if (strcasecmp(key, "j1Max") == 0) {
    settings.j1MaxDeg = strtof(val, &end);
    return end != val && isfinite(settings.j1MaxDeg);
  }
  if (strcasecmp(key, "j2Min") == 0) {
    settings.j2MinDeg = strtof(val, &end);
    return end != val && isfinite(settings.j2MinDeg);
  }
  if (strcasecmp(key, "j2Max") == 0) {
    settings.j2MaxDeg = strtof(val, &end);
    return end != val && isfinite(settings.j2MaxDeg);
  }
  if (strcasecmp(key, "j1Home") == 0) {
    settings.j1HomeDeg = strtof(val, &end);
    return end != val && isfinite(settings.j1HomeDeg);
  }
  if (strcasecmp(key, "j2Home") == 0) {
    settings.j2HomeDeg = strtof(val, &end);
    return end != val && isfinite(settings.j2HomeDeg);
  }
  if (strcasecmp(key, "m1Teeth") == 0) {
    settings.m1Teeth = static_cast<uint8_t>(strtol(val, &end, 10));
    return end != val;
  }
  if (strcasecmp(key, "m2Teeth") == 0) {
    settings.m2Teeth = static_cast<uint8_t>(strtol(val, &end, 10));
    return end != val;
  }
  if (strcasecmp(key, "microsteps") == 0) {
    settings.microsteps = static_cast<uint8_t>(strtol(val, &end, 10));
    return end != val;
  }
  if (strcasecmp(key, "m1Inv") == 0) {
    settings.m1InvertDir = (strtol(val, &end, 10) != 0);
    return end != val;
  }
  if (strcasecmp(key, "m2Inv") == 0) {
    settings.m2InvertDir = (strtol(val, &end, 10) != 0);
    return end != val;
  }
  return false;
}

void handleSerialLine(char* line) {
  while (*line && isspace(static_cast<unsigned char>(*line))) ++line;
  size_t len = strlen(line);
  while (len > 0 && isspace(static_cast<unsigned char>(line[len - 1]))) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  char cmd[16] = {};
  size_t i = 0;
  while (line[i] && !isspace(static_cast<unsigned char>(line[i])) &&
         i + 1 < sizeof(cmd)) {
    cmd[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
    ++i;
  }
  char* args = line + i;
  while (*args && isspace(static_cast<unsigned char>(*args))) ++args;

  // Immediate commands (always allowed, even while busy)
  if (strcmp(cmd, "STOP") == 0 || strcmp(cmd, "!") == 0) {
    triggerStop();
    serialPrintln("OK: Stopped");
    return;
  }
  if (strcmp(cmd, "PING") == 0) {
    serialPrintln("PONG");
    return;
  }
  if (strcmp(cmd, "BOARD") == 0) {
    serialPrintf("BOARD=%s\n", Config::BOARD_NAME);
    return;
  }
  if (strcmp(cmd, "STATUSJ") == 0) {
    printStatusJson();
    return;
  }
  if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "?") == 0) {
    if (strcasecmp(args, "JSON") == 0) {
      printStatusJson();
    } else {
      printStatus();
    }
    return;
  }
  if (strcmp(cmd, "CONFIG") == 0 && (*args == '\0' || strcasecmp(args, "JSON") == 0)) {
    printConfigJson();
    return;
  }
  if (strcmp(cmd, "HELP") == 0) {
    printHelp();
    return;
  }
#if defined(ESP32)
  if (strcmp(cmd, "IP") == 0) {
    serialPrintf("MODE=%s SSID=%s URL=http://%s/ MDNS=http://%s.local/\n",
                 apMode ? "AP" : "STA",
                 activeSsid.c_str(),
                 activeIp.c_str(),
                 Config::MDNS_HOSTNAME);
    return;
  }
#endif

  if (busy || pendingJob.type != Job::Type::None) {
    serialPrintln("ERR: Busy (send STOP to abort)");
    return;
  }

  if (strcmp(cmd, "CONFIG") == 0) {
    if (strncasecmp(args, "SET", 3) == 0 &&
        (args[3] == '\0' || isspace(static_cast<unsigned char>(args[3])))) {
      char* p = args + 3;
      int applied = 0;
      while (*p) {
        while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
        if (!*p) break;
        char* tok = p;
        while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
        if (*p) *p++ = '\0';
        char* eq = strchr(tok, '=');
        if (!eq) {
          serialPrintf("ERR: Invalid config token '%s' (expected key=value)\n", tok);
          return;
        }
        *eq = '\0';
        if (!applyConfigPair(tok, eq + 1)) {
          serialPrintf("ERR: Unknown or invalid config key '%s'\n", tok);
          return;
        }
        ++applied;
      }
      if (applied == 0) {
        serialPrintln("ERR: Usage: CONFIG SET key=value ...");
        return;
      }
      settings.saveMotionAndPen();
      applySettingsToArm();
      lastMessage = "Settings saved";
      serialPrintln("OK: Settings saved");
      return;
    }
    serialPrintln("ERR: Usage: CONFIG [JSON]  or  CONFIG SET key=value ...");
    return;
  }

  if (strcmp(cmd, "PENTEST") == 0) {
    const char* p = args;
    int us = 0;
    if (!parseIntToken(p, us) || us < 500 || us > 2500) {
      serialPrintln("ERR: Usage: PENTEST <500..2500>");
      return;
    }
    arm.setPenPulseRaw(us);
    serialPrintf("OK: Pen pulse %d us\n", us);
    return;
  }

#if defined(ESP32)
  if (strcmp(cmd, "WIFI") == 0) {
    if (strcasecmp(args, "CLEAR") == 0) {
      settings.clearWiFi();
      serialPrintln("OK: Wi-Fi cleared, rebooting into AP mode...");
      pendingRebootAt = millis() + 500;
      return;
    }
    char* sep = strchr(args, ' ');
    if (!sep) {
      serialPrintln("ERR: Usage: WIFI <ssid> <pass>  or  WIFI CLEAR");
      return;
    }
    *sep = '\0';
    char* pass = sep + 1;
    while (*pass == ' ') ++pass;
    settings.saveWiFi(String(args), String(pass));
    serialPrintf("OK: Saved Wi-Fi SSID '%s', rebooting...\n", args);
    pendingRebootAt = millis() + 500;
    return;
  }
#endif

  if (strcmp(cmd, "HOME") == 0 || strcmp(cmd, "G28") == 0) {
    Job job;
    const char* label = "Homing J1 & J2";
    if (strcasecmp(args, "J1") == 0) {
      job.type = Job::Type::HomeJ1;
      label    = "Homing J1";
    } else if (strcasecmp(args, "J2") == 0) {
      job.type = Job::Type::HomeJ2;
      label    = "Homing J2";
    } else if (*args == '\0') {
      job.type = Job::Type::HomeAll;
    } else {
      serialPrintln("ERR: Usage: HOME [J1|J2]");
      return;
    }
    queueJob(std::move(job), label);
    serialPrintf("QUEUED: %s\n", label);
    return;
  }
  if (strcmp(cmd, "PARK") == 0) {
    Job job;
    job.type = Job::Type::Park;
    queueJob(std::move(job), "Parking arm");
    serialPrintln("QUEUED: Parking arm");
    return;
  }
  if (strcmp(cmd, "ENABLE") == 0 || strcmp(cmd, "M17") == 0) {
    arm.setEnabled(true);
    lastMessage = "Motors enabled";
    serialPrintln("OK: Motors enabled");
    return;
  }
  if (strcmp(cmd, "DISABLE") == 0 || strcmp(cmd, "M18") == 0 ||
      strcmp(cmd, "M84") == 0) {
    arm.setEnabled(false);
    lastMessage = "Motors disabled";
    serialPrintln("OK: Motors disabled");
    return;
  }
  if (strcmp(cmd, "ZERO") == 0) {
    float j1 = Config::DEFAULT_ZERO_J1_DEG;
    float j2 = Config::DEFAULT_ZERO_J2_DEG;
    if (*args) {
      const char* p = args;
      if (!parseFloatToken(p, j1) || !parseFloatToken(p, j2)) {
        serialPrintln("ERR: Usage: ZERO [j1 j2]");
        return;
      }
    }
    if (arm.setZero(j1, j2)) {
      lastMessage = "Zeroed";
      serialPrintln("OK: Zeroed");
    } else {
      serialPrintln("ERR: Zero angles out of limits");
    }
    return;
  }
  if (strcmp(cmd, "PEN") == 0 || strcmp(cmd, "M3") == 0 ||
      strcmp(cmd, "M5") == 0) {
    bool down = false;
    if (strcmp(cmd, "M3") == 0) {
      down = true;
    } else if (strcmp(cmd, "M5") == 0) {
      down = false;
    } else if (strcasecmp(args, "DOWN") == 0 || strcmp(args, "1") == 0) {
      down = true;
    } else if (strcasecmp(args, "UP") == 0 || strcmp(args, "0") == 0) {
      down = false;
    } else {
      serialPrintln("ERR: Usage: PEN UP|DOWN");
      return;
    }
    Job job;
    job.type = Job::Type::Pen;
    job.flag = down;
    const char* label = down ? "Pen down" : "Pen up";
    queueJob(std::move(job), label);
    serialPrintf("QUEUED: %s\n", label);
    return;
  }
  if (strcmp(cmd, "MOVE") == 0 || strcmp(cmd, "LINE") == 0) {
    const char* p = args;
    float x = 0.0f, y = 0.0f;
    if (!parseFloatToken(p, x) || !parseFloatToken(p, y)) {
      serialPrintln("ERR: Usage: MOVE|LINE <x> <y>");
      return;
    }
    Joints j{};
    if (!Kinematics::inverse({x, y}, arm.currentJoints(), j)) {
      serialPrintln("ERR: Target unreachable");
      return;
    }
    Job job;
    job.type = (cmd[0] == 'M') ? Job::Type::Travel : Job::Type::DrawLine;
    job.a = x;
    job.b = y;
    const char* label = (cmd[0] == 'M') ? "Moving" : "Drawing line";
    queueJob(std::move(job), label);
    serialPrintf("QUEUED: %s\n", label);
    return;
  }
  if (strcmp(cmd, "JOG") == 0) {
    const char* p = args;
    float dx = 0.0f, dy = 0.0f;
    if (!parseFloatToken(p, dx) || !parseFloatToken(p, dy)) {
      serialPrintln("ERR: Usage: JOG <dx> <dy>");
      return;
    }
    const Vec2 cur = arm.currentPos();
    const Vec2 target{cur.x + dx, cur.y + dy};
    Joints j{};
    if (!Kinematics::inverse(target, arm.currentJoints(), j)) {
      serialPrintln("ERR: Jog target unreachable");
      return;
    }
    Job job;
    job.type = Job::Type::Travel;
    job.a = target.x;
    job.b = target.y;
    queueJob(std::move(job), "Jogging");
    serialPrintln("QUEUED: Jogging");
    return;
  }
  if (strcmp(cmd, "G0") == 0 || strcmp(cmd, "G00") == 0 ||
      strcmp(cmd, "G1") == 0 || strcmp(cmd, "G01") == 0) {
    Vec2 target = arm.currentPos();
    const bool hasX = parseGCodeCoord(args, 'X', target.x);
    const bool hasY = parseGCodeCoord(args, 'Y', target.y);
    if (!hasX && !hasY) {
      serialPrintln("ERR: Missing X/Y");
      return;
    }
    Joints j{};
    if (!Kinematics::inverse(target, arm.currentJoints(), j)) {
      serialPrintln("ERR: Target unreachable");
      return;
    }
    const bool isDraw = (cmd[1] == '1' || (cmd[1] == '0' && cmd[2] == '1'));
    Job job;
    job.type = isDraw ? Job::Type::DrawLine : Job::Type::Travel;
    job.a = target.x;
    job.b = target.y;
    const char* label = isDraw ? "G1 draw" : "G0 travel";
    queueJob(std::move(job), label);
    serialPrintf("QUEUED: %s\n", label);
    return;
  }
  if (strcmp(cmd, "JOINTS") == 0) {
    const char* p = args;
    float j1 = 0.0f, j2 = 0.0f;
    if (!parseFloatToken(p, j1) || !parseFloatToken(p, j2)) {
      serialPrintln("ERR: Usage: JOINTS <j1> <j2>");
      return;
    }
    if (!Kinematics::jointsInLimits({j1, j2})) {
      serialPrintln("ERR: Joint angle out of limits");
      return;
    }
    Job job;
    job.type = Job::Type::Joints;
    job.a = j1;
    job.b = j2;
    queueJob(std::move(job), "Moving joints");
    serialPrintln("QUEUED: Moving joints");
    return;
  }
  if (strcmp(cmd, "TEXT") == 0) {
    if (!*args) {
      serialPrintln("ERR: Usage: TEXT <message>");
      return;
    }
    Job job;
    job.type      = Job::Type::WriteText;
    job.a         = Config::DEFAULT_TEXT_X;
    job.b         = Config::DEFAULT_TEXT_Y;
    job.height    = Config::DEFAULT_CHAR_HEIGHT;
    job.angle     = 0.0f;
    job.autoHome  = settings.autoHome;
    job.parkAfter = settings.parkAfter;
    job.text      = unescapeText(args);
    queueJob(std::move(job), "Writing text");
    serialPrintln("QUEUED: Writing text");
    return;
  }
  if (strcmp(cmd, "WRITE") == 0) {
    const char* p = args;
    float x = 0.0f, y = 0.0f, h = 0.0f;
    if (!parseFloatToken(p, x) || !parseFloatToken(p, y) || !parseFloatToken(p, h)) {
      serialPrintln("ERR: Usage: WRITE <x> <y> <height> <text>");
      return;
    }
    p = skipSpaces(p);
    if (!*p) {
      serialPrintln("ERR: Usage: WRITE <x> <y> <height> <text>");
      return;
    }
    Job job;
    job.type      = Job::Type::WriteText;
    job.a         = x;
    job.b         = y;
    job.height    = h;
    job.angle     = 0.0f;
    job.autoHome  = settings.autoHome;
    job.parkAfter = settings.parkAfter;
    job.text      = unescapeText(p);
    queueJob(std::move(job), "Writing text");
    serialPrintln("QUEUED: Writing text");
    return;
  }
  if (strcmp(cmd, "WRITEEX") == 0) {
    const char* p = args;
    float x = 0.0f, y = 0.0f, h = 0.0f, angle = 0.0f;
    int ah = 0, pk = 0;
    if (!parseFloatToken(p, x) || !parseFloatToken(p, y) ||
        !parseFloatToken(p, h) || !parseFloatToken(p, angle) ||
        !parseIntToken(p, ah) || !parseIntToken(p, pk)) {
      serialPrintln("ERR: Usage: WRITEEX <x> <y> <h> <angle> <autoHome 0|1> <parkAfter 0|1> <text>");
      return;
    }
    p = skipSpaces(p);
    if (!*p) {
      serialPrintln("ERR: Text is empty");
      return;
    }
    Job job;
    job.type      = Job::Type::WriteText;
    job.a         = x;
    job.b         = y;
    job.height    = h;
    job.angle     = angle;
    job.autoHome  = (ah != 0);
    job.parkAfter = (pk != 0);
    job.text      = unescapeText(p);
    queueJob(std::move(job), "Writing text");
    serialPrintln("QUEUED: Writing text");
    return;
  }
  if (strcmp(cmd, "PATH") == 0) {
    char sub[12] = {};
    size_t si = 0;
    while (args[si] && !isspace(static_cast<unsigned char>(args[si])) &&
           si + 1 < sizeof(sub)) {
      sub[si] = static_cast<char>(toupper(static_cast<unsigned char>(args[si])));
      ++si;
    }
    const char* rest = skipSpaces(args + si);

    if (strcmp(sub, "BEGIN") == 0 || strcmp(sub, "CLEAR") == 0) {
      stagedPaths.clear();
      stagedPointCount = 0;
      serialPrintln("OK: Path buffer cleared");
      return;
    }
    if (strcmp(sub, "POLY") == 0) {
      stagedPaths.emplace_back();
      serialPrintln("OK: Polyline started");
      return;
    }
    if (strcmp(sub, "PT") == 0) {
      float x = 0.0f, y = 0.0f;
      if (!parseFloatToken(rest, x) || !parseFloatToken(rest, y)) {
        serialPrintln("ERR: Usage: PATH PT <x> <y>");
        return;
      }
      if (stagedPointCount + 1 > Config::MAX_PATH_POINTS) {
        serialPrintln("ERR: Path point limit reached");
        return;
      }
      if (stagedPaths.empty()) stagedPaths.emplace_back();
      stagedPaths.back().push_back({x, y});
      ++stagedPointCount;
      serialPrintln("OK");
      return;
    }
    if (strcmp(sub, "PTS") == 0) {
      if (stagedPaths.empty()) stagedPaths.emplace_back();
      if (!appendPointList(rest, stagedPaths.back(), stagedPointCount)) {
        serialPrintln("ERR: Invalid points or point limit reached");
        return;
      }
      serialPrintln("OK");
      return;
    }
    if (strcmp(sub, "RUN") == 0) {
      if (stagedPointCount == 0) {
        serialPrintln("ERR: Path buffer is empty");
        return;
      }
      int ah = settings.autoHome ? 1 : 0;
      int pk = settings.parkAfter ? 1 : 0;
      if (*rest) {
        if (parseIntToken(rest, ah)) {
          parseIntToken(rest, pk);
        }
      }
      Job job;
      job.type      = Job::Type::DrawPaths;
      job.autoHome  = (ah != 0);
      job.parkAfter = (pk != 0);
      job.paths     = std::move(stagedPaths);
      stagedPaths.clear();
      stagedPointCount = 0;
      queueJob(std::move(job), "Drawing sketch");
      serialPrintln("QUEUED: Drawing sketch");
      return;
    }
    serialPrintln("ERR: Usage: PATH BEGIN|POLY|PT|PTS|RUN|CLEAR");
    return;
  }

  if (strcmp(cmd, "GEOM") == 0) {
    if (args[0] == '\0') {
      serialPrintf(
          "GEOM L1=%.1f L2=%.1f J1=[%.1f..%.1f] J2=[%.1f..%.1f] HOME=(%.1f,%.1f) M1=%uT M2=%uT MS=%u INV=(%d,%d)\n",
          settings.link1Mm, settings.link2Mm,
          settings.j1MinDeg, settings.j1MaxDeg,
          settings.j2MinDeg, settings.j2MaxDeg,
          settings.j1HomeDeg, settings.j2HomeDeg,
          static_cast<unsigned>(settings.m1Teeth),
          static_cast<unsigned>(settings.m2Teeth),
          static_cast<unsigned>(settings.microsteps),
          settings.m1InvertDir ? 1 : 0, settings.m2InvertDir ? 1 : 0);
      return;
    }
    const char* p = args;
    float l1 = 0.0f, l2 = 0.0f;
    if (!parseFloatToken(p, l1) || !parseFloatToken(p, l2)) {
      serialPrintln("ERR: Usage: GEOM [l1_mm l2_mm]");
      return;
    }
    settings.link1Mm = l1;
    settings.link2Mm = l2;
    settings.saveMotionAndPen();
    applySettingsToArm();
    serialPrintf("OK: Saved L1=%.1f mm, L2=%.1f mm\n", settings.link1Mm, settings.link2Mm);
    return;
  }

  serialPrintln("ERR: Unknown command (type HELP)");
}

void pollSerial() {
  while (serialAvailable() > 0) {
    const int ch = serialReadByte();
    if (ch < 0) break;
    const char c = static_cast<char>(ch);
    if (c == '\n' || c == '\r') {
      if (serialLen > 0) {
        serialBuf[serialLen] = '\0';
        serialLen = 0;
        handleSerialLine(serialBuf);
        return;
      }
    } else if (serialLen + 1 < sizeof(serialBuf)) {
      serialBuf[serialLen++] = c;
    }
  }
}

void pollIO() {
#if defined(ESP32)
  if (apMode) {
    dnsServer.processNextRequest();
  }
  server.handleClient();
#endif
  pollSerial();
}

#if defined(ESP32)
void setupWeb() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", WEB_UI_HTML);
  });

  server.on("/status", HTTP_GET, []() {
    char buf[448];
    formatStatusJson(buf, sizeof(buf));
    server.send(200, "application/json", buf);
  });

  server.on("/config", HTTP_GET, []() {
    char buf[448];
    formatConfigJson(buf, sizeof(buf));
    server.send(200, "application/json", buf);
  });

  server.on("/config", HTTP_POST, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    if (server.hasArg("penUpUs"))     settings.penUpUs = server.arg("penUpUs").toInt();
    if (server.hasArg("penDownUs"))   settings.penDownUs = server.arg("penDownUs").toInt();
    if (server.hasArg("penSettleMs")) settings.penSettleMs = static_cast<uint16_t>(server.arg("penSettleMs").toInt());
    if (server.hasArg("drawSpeed"))   settings.drawSpeedMmS = server.arg("drawSpeed").toFloat();
    if (server.hasArg("travelSpeed")) settings.travelSpeedDegS = server.arg("travelSpeed").toFloat();
    if (server.hasArg("autoHome"))    settings.autoHome = (server.arg("autoHome") == "1");
    if (server.hasArg("parkAfter"))   settings.parkAfter = (server.arg("parkAfter") == "1");
    if (server.hasArg("l1"))          settings.link1Mm = server.arg("l1").toFloat();
    if (server.hasArg("l2"))          settings.link2Mm = server.arg("l2").toFloat();
    if (server.hasArg("j1Min"))       settings.j1MinDeg = server.arg("j1Min").toFloat();
    if (server.hasArg("j1Max"))       settings.j1MaxDeg = server.arg("j1Max").toFloat();
    if (server.hasArg("j2Min"))       settings.j2MinDeg = server.arg("j2Min").toFloat();
    if (server.hasArg("j2Max"))       settings.j2MaxDeg = server.arg("j2Max").toFloat();
    if (server.hasArg("j1Home"))      settings.j1HomeDeg = server.arg("j1Home").toFloat();
    if (server.hasArg("j2Home"))      settings.j2HomeDeg = server.arg("j2Home").toFloat();
    if (server.hasArg("m1Teeth"))     settings.m1Teeth = static_cast<uint8_t>(server.arg("m1Teeth").toInt());
    if (server.hasArg("m2Teeth"))     settings.m2Teeth = static_cast<uint8_t>(server.arg("m2Teeth").toInt());
    if (server.hasArg("microsteps"))  settings.microsteps = static_cast<uint8_t>(server.arg("microsteps").toInt());
    if (server.hasArg("m1Inv"))       settings.m1InvertDir = (server.arg("m1Inv") == "1");
    if (server.hasArg("m2Inv"))       settings.m2InvertDir = (server.arg("m2Inv") == "1");
    settings.saveMotionAndPen();
    applySettingsToArm();
    lastMessage = "Settings saved";
    server.send(200, "text/plain", "Settings saved");
  });

  server.on("/pen_test", HTTP_GET, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const int us = server.arg("us").toInt();
    if (us < 500 || us > 2500) {
      server.send(400, "text/plain", "Pulse must be 500..2500 us");
      return;
    }
    arm.setPenPulseRaw(us);
    server.send(200, "text/plain", "OK");
  });

  server.on("/stop", HTTP_GET, []() {
    triggerStop();
    server.send(200, "text/plain", "Stopped");
  });

  server.on("/home", HTTP_GET, []() {
    Job job;
    const String axis = server.arg("axis");
    const char* label = "Homing J1 & J2";
    if (axis == "j1") {
      job.type = Job::Type::HomeJ1;
      label = "Homing J1";
    } else if (axis == "j2") {
      job.type = Job::Type::HomeJ2;
      label = "Homing J2";
    } else {
      job.type = Job::Type::HomeAll;
    }
    if (!queueJob(std::move(job), label)) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/park", HTTP_GET, []() {
    Job job;
    job.type = Job::Type::Park;
    if (!queueJob(std::move(job), "Parking arm")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/motors", HTTP_GET, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const bool en = (server.arg("en") != "0");
    arm.setEnabled(en);
    lastMessage = en ? "Motors enabled" : "Motors disabled";
    server.send(200, "text/plain", lastMessage.c_str());
  });

  server.on("/zero", HTTP_GET, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const float j1 = server.hasArg("j1") ? server.arg("j1").toFloat()
                                         : Config::DEFAULT_ZERO_J1_DEG;
    const float j2 = server.hasArg("j2") ? server.arg("j2").toFloat()
                                         : Config::DEFAULT_ZERO_J2_DEG;
    if (!arm.setZero(j1, j2)) {
      server.send(400, "text/plain", "Zero angles out of limits");
      return;
    }
    lastMessage = "Zeroed";
    server.send(200, "text/plain", "Zeroed");
  });

  server.on("/pen", HTTP_GET, []() {
    Job job;
    job.type = Job::Type::Pen;
    job.flag = (server.arg("down") == "1");
    if (!queueJob(std::move(job), job.flag ? "Pen down" : "Pen up")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/move", HTTP_GET, []() {
    const float x = server.arg("x").toFloat();
    const float y = server.arg("y").toFloat();
    const bool draw = (server.arg("draw") == "1");
    Joints j{};
    if (!Kinematics::inverse({x, y}, arm.currentJoints(), j)) {
      server.send(400, "text/plain", "Target unreachable");
      return;
    }
    Job job;
    job.type = draw ? Job::Type::DrawLine : Job::Type::Travel;
    job.a = x;
    job.b = y;
    if (!queueJob(std::move(job), draw ? "Drawing line" : "Moving")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/jog", HTTP_GET, []() {
    const float dx = server.arg("dx").toFloat();
    const float dy = server.arg("dy").toFloat();
    const Vec2 cur = arm.currentPos();
    const Vec2 target{cur.x + dx, cur.y + dy};
    Joints j{};
    if (!Kinematics::inverse(target, arm.currentJoints(), j)) {
      server.send(400, "text/plain", "Jog target unreachable");
      return;
    }
    Job job;
    job.type = Job::Type::Travel;
    job.a = target.x;
    job.b = target.y;
    if (!queueJob(std::move(job), "Jogging")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/joints", HTTP_GET, []() {
    const float j1 = server.arg("j1").toFloat();
    const float j2 = server.arg("j2").toFloat();
    if (!Kinematics::jointsInLimits({j1, j2})) {
      server.send(400, "text/plain", "Joint angle out of limits");
      return;
    }
    Job job;
    job.type = Job::Type::Joints;
    job.a = j1;
    job.b = j2;
    if (!queueJob(std::move(job), "Moving joints")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/write", HTTP_ANY, []() {
    String txt = server.arg("text");
    txt.trim();
    if (txt.isEmpty()) {
      server.send(400, "text/plain", "Text is empty");
      return;
    }
    if (txt.length() > 512) {
      server.send(400, "text/plain", "Text too long (max 512 chars)");
      return;
    }
    Job job;
    job.type      = Job::Type::WriteText;
    job.a         = server.hasArg("x") ? server.arg("x").toFloat() : Config::DEFAULT_TEXT_X;
    job.b         = server.hasArg("y") ? server.arg("y").toFloat() : Config::DEFAULT_TEXT_Y;
    job.height    = server.hasArg("h") ? server.arg("h").toFloat() : Config::DEFAULT_CHAR_HEIGHT;
    job.angle     = server.hasArg("a") ? server.arg("a").toFloat() : 0.0f;
    job.autoHome  = server.hasArg("autoHome") ? (server.arg("autoHome") == "1") : settings.autoHome;
    job.parkAfter = server.hasArg("parkAfter") ? (server.arg("parkAfter") == "1") : settings.parkAfter;
    job.text      = txt.c_str();
    if (!queueJob(std::move(job), "Writing text")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/draw", HTTP_POST, []() {
    const String raw = server.arg("paths");
    if (raw.isEmpty()) {
      server.send(400, "text/plain", "No paths provided");
      return;
    }
    Job job;
    job.type      = Job::Type::DrawPaths;
    job.autoHome  = server.hasArg("autoHome") ? (server.arg("autoHome") == "1") : settings.autoHome;
    job.parkAfter = server.hasArg("parkAfter") ? (server.arg("parkAfter") == "1") : settings.parkAfter;
    if (!parsePaths(raw, job.paths)) {
      server.send(400, "text/plain", "Invalid path format or too many points");
      return;
    }
    if (!queueJob(std::move(job), "Drawing sketch")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/wifi/scan", HTTP_GET, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/false);
    String json = "[";
    std::vector<String> seen;
    bool first = true;
    for (int i = 0; i < n; ++i) {
      String ssid = WiFi.SSID(i);
      if (ssid.isEmpty()) continue;
      bool dup = false;
      for (const auto& s : seen) {
        if (s == ssid) { dup = true; break; }
      }
      if (dup) continue;
      seen.push_back(ssid);
      if (!first) json += ",";
      first = false;
      json += "{\"ssid\":\"";
      json += escapeJson(ssid);
      json += "\",\"rssi\":";
      json += String(WiFi.RSSI(i));
      json += ",\"open\":";
      json += (WiFi.encryptionType(i) == WIFI_AUTH_OPEN) ? "1" : "0";
      json += "}";
    }
    json += "]";
    WiFi.scanDelete();
    server.send(200, "application/json", json);
  });

  server.on("/wifi/save", HTTP_POST, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    String ssid = server.arg("ssid");
    ssid.trim();
    if (ssid.isEmpty()) {
      server.send(400, "text/plain", "SSID cannot be empty");
      return;
    }
    const String pass = server.arg("pass");
    settings.saveWiFi(ssid, pass);
    lastMessage = "Wi-Fi saved, rebooting...";
    server.send(200, "text/plain", "Saved Wi-Fi credentials. Rebooting to connect...");
    pendingRebootAt = millis() + 800;
  });

  server.on("/wifi/forget", HTTP_POST, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    settings.clearWiFi();
    lastMessage = "Wi-Fi cleared, rebooting to AP...";
    server.send(200, "text/plain", "Cleared Wi-Fi credentials. Rebooting into AP mode...");
    pendingRebootAt = millis() + 800;
  });

  // Captive portal redirect in AP mode
  server.onNotFound([]() {
    if (apMode) {
      server.sendHeader("Location", String("http://") + activeIp + "/", true);
      server.send(302, "text/plain", "");
    } else {
      server.send(404, "text/plain", "Not found");
    }
  });

  server.begin();
}

void setupWiFi() {
  WiFi.setHostname(Config::MDNS_HOSTNAME);

  if (!settings.wifiSsid.isEmpty()) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(settings.wifiSsid.c_str(), settings.wifiPass.c_str());
    serialPrintf("Connecting to Wi-Fi '%s'...", settings.wifiSsid.c_str());
    const uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
      delay(250);
      serialPrint(".");
    }
    serialPrintln("");

    if (WiFi.status() == WL_CONNECTED) {
      apMode     = false;
      activeIp   = WiFi.localIP().toString();
      activeSsid = settings.wifiSsid;
      if (MDNS.begin(Config::MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
      }
      serialPrintf("Wi-Fi connected! Open http://%s/ or http://%s.local/\n",
                   activeIp.c_str(), Config::MDNS_HOSTNAME);
      return;
    }
    serialPrintln("Wi-Fi connection failed; falling back to AP mode.");
  }

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(Config::AP_SSID, Config::AP_PASS);
  apMode     = true;
  activeIp   = WiFi.softAPIP().toString();
  activeSsid = Config::AP_SSID;

  dnsServer.start(53, "*", WiFi.softAPIP());
  if (MDNS.begin(Config::MDNS_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
  }
  serialPrintf("AP mode (%s / %s): http://%s/ or http://%s.local/\n",
               Config::AP_SSID, Config::AP_PASS,
               activeIp.c_str(), Config::MDNS_HOSTNAME);
}
#endif

void executeJob(const Job& job) {
  busy = true;
  arm.clearStop();
  arm.resetProgress();

  bool ok = false;
  switch (job.type) {
    case Job::Type::HomeAll:
      ok = arm.home();
      lastMessage = ok ? "Homing complete"
                       : (arm.isStopRequested() ? "Stopped" : "Homing failed");
      break;

    case Job::Type::HomeJ1:
      ok = arm.homeJ1();
      lastMessage = ok ? "J1 homed"
                       : (arm.isStopRequested() ? "Stopped" : "J1 homing failed");
      break;

    case Job::Type::HomeJ2:
      ok = arm.homeJ2();
      lastMessage = ok ? "J2 homed"
                       : (arm.isStopRequested() ? "Stopped" : "J2 homing failed");
      break;

    case Job::Type::Park:
      ok = arm.park();
      lastMessage = ok ? "Parked"
                       : (arm.isStopRequested() ? "Stopped" : "Park failed");
      break;

    case Job::Type::Pen:
      arm.setPen(job.flag);
      ok = !arm.isStopRequested();
      lastMessage = ok ? (job.flag ? "Pen down" : "Pen up") : "Stopped";
      break;

    case Job::Type::Travel:
      ok = arm.travelTo({job.a, job.b});
      lastMessage = ok ? "Move complete"
                       : (arm.isStopRequested() ? "Stopped" : "Move failed");
      break;

    case Job::Type::DrawLine:
      ok = arm.drawTo({job.a, job.b});
      lastMessage = ok ? "Line complete"
                       : (arm.isStopRequested() ? "Stopped" : "Line unreachable");
      break;

    case Job::Type::Joints:
      ok = arm.moveJoints({job.a, job.b});
      lastMessage = ok ? "Joints moved"
                       : (arm.isStopRequested() ? "Stopped" : "Joint move failed");
      break;

    case Job::Type::WriteText:
      if (job.autoHome && !arm.isHomed()) {
        lastMessage = "Auto-homing before write...";
        if (!arm.home()) {
          ok = false;
          lastMessage = arm.isStopRequested() ? "Stopped" : "Auto-home failed";
          break;
        }
      }
      lastMessage = "Writing text...";
      ok = arm.writeText(job.text.c_str(), job.a, job.b, job.height, job.angle);
      if (ok && job.parkAfter && !arm.isStopRequested()) {
        lastMessage = "Parking after write...";
        arm.park();
      }
      lastMessage = ok ? "Write complete"
                       : (arm.isStopRequested() ? "Stopped" : "Text out of reach");
      break;

    case Job::Type::DrawPaths:
      if (job.autoHome && !arm.isHomed()) {
        lastMessage = "Auto-homing before draw...";
        if (!arm.home()) {
          ok = false;
          lastMessage = arm.isStopRequested() ? "Stopped" : "Auto-home failed";
          break;
        }
      }
      lastMessage = "Drawing sketch...";
      ok = arm.drawPaths(job.paths);
      if (ok && job.parkAfter && !arm.isStopRequested()) {
        lastMessage = "Parking after draw...";
        arm.park();
      }
      lastMessage = ok ? "Sketch complete"
                       : (arm.isStopRequested() ? "Stopped" : "Sketch out of reach");
      break;

    case Job::Type::None:
      ok = true;
      break;
  }

  busy = false;
  serialPrintf("%s: %s\n", ok ? "OK" : "ERR", lastMessage.c_str());
}

}  // namespace

void setup() {
#if defined(ARDUINO_ARCH_LPC176X)
  CDC_Init();
  USB_Init();
  USB_Connect(FALSE);
  delay(500);
  USB_Connect(TRUE);
  UsbSerial.begin(115200);
#else
  Serial.begin(115200);
#endif
  settings.load();
  applySettingsToArm();
  arm.begin(pollIO);
#if defined(ESP32)
  setupWiFi();
  setupWeb();
#endif
  serialPrintf("PenWriter ready (%s). Type HELP for commands.\n", Config::BOARD_NAME);
}

void loop() {
  pollIO();

#if defined(ESP32)
  if (pendingRebootAt != 0 && static_cast<int32_t>(millis() - pendingRebootAt) >= 0) {
    ESP.restart();
  }
#endif

  if (!busy && pendingJob.type != Job::Type::None) {
    Job job = std::move(pendingJob);
    pendingJob.type = Job::Type::None;
    pendingJob.paths.clear();
    executeJob(job);
  }

  delay(1);
}
