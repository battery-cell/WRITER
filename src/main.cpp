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
#elif defined(__AVR__)
#include <avr/pgmspace.h>
#endif
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
  Type  type      = Type::None;
  float a         = 0.0f;
  float b         = 0.0f;
  float height    = Config::DEFAULT_CHAR_HEIGHT;
  float angle     = 0.0f;
  bool  flag      = false;
  bool  autoHome  = false;
  bool  parkAfter = false;
  char  text[Config::MAX_TEXT_LEN + 1] = {};
};

Job        pendingJob;
PathBuffer pathBuf;
bool       busy = false;
char       lastMessage[64] = "Ready";

#if defined(__AVR__)
void setLastMessageP(const char* progmemMsg) {
  if (!progmemMsg) {
    lastMessage[0] = '\0';
    return;
  }
  strncpy_P(lastMessage, progmemMsg, sizeof(lastMessage) - 1);
  lastMessage[sizeof(lastMessage) - 1] = '\0';
}
#define SET_LAST_MSG(s) setLastMessageP(PSTR(s))
#else
void setLastMessage(const char* msg) {
  if (!msg) {
    lastMessage[0] = '\0';
    return;
  }
  strncpy(lastMessage, msg, sizeof(lastMessage) - 1);
  lastMessage[sizeof(lastMessage) - 1] = '\0';
}
#define SET_LAST_MSG(s) setLastMessage(s)
#endif

#if defined(ESP32)
constexpr size_t SERIAL_BUF_SIZE = 512;
constexpr size_t PRINTF_BUF_SIZE = 512;
constexpr size_t JSON_BUF_SIZE   = 448;
#elif defined(__AVR__)
constexpr size_t SERIAL_BUF_SIZE = 256;
constexpr size_t PRINTF_BUF_SIZE = 256;
constexpr size_t JSON_BUF_SIZE   = 384;
#else
constexpr size_t SERIAL_BUF_SIZE = 384;
constexpr size_t PRINTF_BUF_SIZE = 512;
constexpr size_t JSON_BUF_SIZE   = 448;
#endif

char   serialBuf[SERIAL_BUF_SIZE];
size_t serialLen = 0;

// ================= HOST SERIAL ABSTRACTION =================
// MKS Gen V1.4 (ATmega2560) and ESP32 use UART0 USB-Serial bridge (`Serial`).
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

#if defined(__AVR__)
void serialPrintP(const char* progmemStr) {
  if (!progmemStr) return;
  char c;
  while ((c = static_cast<char>(pgm_read_byte(progmemStr++))) != '\0') {
    Serial.write(static_cast<uint8_t>(c));
  }
}

void serialPrintlnP(const char* progmemStr) {
  serialPrintP(progmemStr);
  Serial.write('\n');
}

void serialPrintfP(const char* progmemFmt, ...) {
  char buf[PRINTF_BUF_SIZE];
  va_list args;
  va_start(args, progmemFmt);
  const int n = vsnprintf_P(buf, sizeof(buf), progmemFmt, args);
  va_end(args);
  if (n <= 0) return;
  const size_t len = (static_cast<size_t>(n) < sizeof(buf))
                         ? static_cast<size_t>(n)
                         : (sizeof(buf) - 1);
  serialWriteRaw(buf, len);
}

#define S_PRINT(s)      serialPrintP(PSTR(s))
#define S_PRINTLN(s)    serialPrintlnP(PSTR(s))
#define S_PRINTF(f, ...) serialPrintfP(PSTR(f), ##__VA_ARGS__)
#else
void serialPrintf(const char* fmt, ...) {
  char buf[PRINTF_BUF_SIZE];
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

#define S_PRINT(s)      serialPrint(s)
#define S_PRINTLN(s)    serialPrintln(s)
#define S_PRINTF(f, ...) serialPrintf(f, ##__VA_ARGS__)
#endif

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

// ================= PARSING & STRING HELPERS =================
// Avoid sscanf("%f") so float parsing works reliably across AVR, LPC176x, and ESP32.

inline float parseFloatRaw(const char* s, char** end) {
#if defined(__AVR__)
  return static_cast<float>(strtod(s, end));
#else
  return strtof(s, end);
#endif
}

const char* skipSpaces(const char* p) {
  while (p && *p && isspace(static_cast<unsigned char>(*p))) ++p;
  return p;
}

bool parseFloatToken(const char*& p, float& out) {
  p = skipSpaces(p);
  if (!p || !*p) return false;
  char* end = nullptr;
  const float v = parseFloatRaw(p, &end);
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

void unescapeTextInto(const char* raw, char* out, size_t outSize) {
  if (!out || outSize == 0) return;
  size_t w = 0;
  if (raw) {
    for (const char* p = raw; *p && w + 1 < outSize; ++p) {
      if (*p == '\\' && *(p + 1) != '\0') {
        ++p;
        if (*p == 'n') {
          out[w++] = '\n';
        } else if (*p == 'r') {
          out[w++] = '\r';
        } else if (*p == 't') {
          out[w++] = '\t';
        } else {
          out[w++] = *p;
        }
      } else {
        out[w++] = *p;
      }
    }
  }
  out[w] = '\0';
}

void escapeJsonInto(const char* s, char* out, size_t outSize) {
  if (!out || outSize == 0) return;
  size_t w = 0;
  if (s) {
    for (size_t i = 0; s[i] != '\0' && w + 1 < outSize; ++i) {
      const char c = s[i];
      if (c == '"' || c == '\\') {
        if (w + 2 >= outSize) break;
        out[w++] = '\\';
        out[w++] = c;
      } else if (c == '\n') {
        if (w + 2 >= outSize) break;
        out[w++] = '\\';
        out[w++] = 'n';
      } else if (c == '\r') {
        if (w + 2 >= outSize) break;
        out[w++] = '\\';
        out[w++] = 'r';
      } else if (static_cast<unsigned char>(c) >= 0x20) {
        out[w++] = c;
      }
    }
  }
  out[w] = '\0';
}

#if defined(ESP32)
String escapeJson(const String& s) {
  char buf[160];
  escapeJsonInto(s.c_str(), buf, sizeof(buf));
  return String(buf);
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
  char msgEsc[96];
  escapeJsonInto(lastMessage, msgEsc, sizeof(msgEsc));

#if defined(ESP32)
  const char* wifiModeStr = apMode ? "AP" : "STA";
  char ipEsc[48];
  char ssidEsc[80];
  escapeJsonInto(activeIp.c_str(), ipEsc, sizeof(ipEsc));
  escapeJsonInto(activeSsid.c_str(), ssidEsc, sizeof(ssidEsc));
  const char* hostStr = Config::MDNS_HOSTNAME;
#else
  const char* wifiModeStr = "USB";
  const char* ipEsc       = "USB";
  const char* ssidEsc     = Config::BOARD_NAME;
  const char* hostStr     = "usb-serial";
#endif

#if defined(__AVR__)
  return snprintf_P(
      buf, bufSize,
      PSTR("{\"x\":%.2f,\"y\":%.2f,\"j1\":%.2f,\"j2\":%.2f,"
           "\"pen\":%d,\"enabled\":%d,\"homed\":%d,\"sw1\":%d,\"sw2\":%d,"
           "\"busy\":%d,\"progDone\":%u,\"progTotal\":%u,"
           "\"board\":\"%s\",\"wifiMode\":\"%s\",\"ip\":\"%s\",\"ssid\":\"%s\",\"host\":\"%s\","
           "\"msg\":\"%s\"}"),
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
      ipEsc,
      ssidEsc,
      hostStr,
      msgEsc);
#else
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
      ipEsc,
      ssidEsc,
      hostStr,
      msgEsc);
#endif
}

int formatConfigJson(char* buf, size_t bufSize) {
#if defined(__AVR__)
  return snprintf_P(
      buf, bufSize,
      PSTR("{\"penUpUs\":%d,\"penDownUs\":%d,\"penSettleMs\":%u,"
           "\"drawSpeed\":%.1f,\"travelSpeed\":%.1f,"
           "\"autoHome\":%d,\"parkAfter\":%d,"
           "\"l1\":%.1f,\"l2\":%.1f,"
           "\"j1Min\":%.1f,\"j1Max\":%.1f,\"j2Min\":%.1f,\"j2Max\":%.1f,"
           "\"j1Home\":%.1f,\"j2Home\":%.1f,"
           "\"m1Teeth\":%u,\"m2Teeth\":%u,\"microsteps\":%u,"
           "\"m1Inv\":%d,\"m2Inv\":%d}"),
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
#else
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
#endif
}

void printStatus() {
  const Joints j = arm.currentJoints();
  const Vec2   p = arm.currentPos();
#if defined(ESP32)
  const char* ipStr = activeIp.c_str();
#else
  const char* ipStr = "USB";
#endif
  S_PRINTF(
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
      lastMessage);
}

void printStatusJson() {
  char buf[JSON_BUF_SIZE];
  formatStatusJson(buf, sizeof(buf));
  S_PRINT("JSON:");
  serialPrintln(buf);
}

void printConfigJson() {
  char buf[JSON_BUF_SIZE];
  formatConfigJson(buf, sizeof(buf));
  S_PRINT("JSON:");
  serialPrintln(buf);
}

void printHelp() {
  S_PRINTLN("Commands:");
  S_PRINTLN("  PING                                  Check connection (replies PONG)");
  S_PRINTLN("  BOARD                                 Show firmware target board");
  S_PRINTLN("  HOME [J1|J2]                          Home J1 & J2 (or one joint) (G28)");
  S_PRINTLN("  PARK                                  Lift pen and move arm to park pose");
  S_PRINTLN("  WRITE <x> <y> <h> <text>              Write text at (x,y), char height h (mm)");
  S_PRINTLN("  WRITEEX <x> <y> <h> <a> <ah> <pk> <t> Write text with angle, autoHome, parkAfter");
  S_PRINTLN("  TEXT <text>                           Write text at default position/height");
  S_PRINTLN("  MOVE <x> <y>                          Pen up + move to (x,y)");
  S_PRINTLN("  LINE <x> <y>                          Pen down + draw straight line to (x,y)");
  S_PRINTLN("  JOG <dx> <dy>                         Pen up + relative move (dx,dy)");
  S_PRINTLN("  JOINTS <j1> <j2>                      Move J1 and J2 directly (deg)");
  S_PRINTLN("  PEN UP|DOWN | PENTEST <us>            Raise/lower pen or test raw servo pulse");
  S_PRINTLN("  PATH BEGIN|POLY|PT|PTS|RUN|CLEAR      Upload and draw multi-stroke polylines");
  S_PRINTLN("  ZERO [j1 j2]                          Set current pose as (-90,0) or (j1,j2)");
  S_PRINTLN("  GEOM [l1 l2]                          Show or set link lengths L1 L2 (mm)");
  S_PRINTLN("  CONFIG [JSON] | CONFIG SET k=v ...    Read or update runtime settings");
  S_PRINTLN("  ENABLE | DISABLE                      Enable or release stepper drivers (M17/M18)");
#if defined(ESP32)
  S_PRINTLN("  WIFI <ssid> <pass> | WIFI CLEAR | IP  Configure or inspect Wi-Fi");
#endif
  S_PRINTLN("  G0/G1 X.. Y.. / G28 / M3 / M5         Basic G-code support");
  S_PRINTLN("  STATUS [JSON] | STOP | HELP");
}

bool isJobBusy() {
  return busy || pendingJob.type != Job::Type::None;
}

void resetPendingJob() {
  pendingJob.type      = Job::Type::None;
  pendingJob.a         = 0.0f;
  pendingJob.b         = 0.0f;
  pendingJob.height    = Config::DEFAULT_CHAR_HEIGHT;
  pendingJob.angle     = 0.0f;
  pendingJob.flag      = false;
  pendingJob.autoHome  = false;
  pendingJob.parkAfter = false;
  pendingJob.text[0]   = '\0';
}

void triggerStop() {
  arm.requestStop();
  if (!busy) {
    pendingJob.type = Job::Type::None;
    pathBuf.clear();
  }
  SET_LAST_MSG("Stopped");
}

bool parseGCodeCoord(const char* s, char axis, float& out) {
  const char upper = static_cast<char>(toupper(static_cast<unsigned char>(axis)));
  for (const char* p = s; *p; ++p) {
    if (toupper(static_cast<unsigned char>(*p)) == upper &&
        (p == s || isspace(static_cast<unsigned char>(*(p - 1))))) {
      char* end = nullptr;
      const float val = parseFloatRaw(p + 1, &end);
      if (end != p + 1 && isfinite(val)) {
        out = val;
        return true;
      }
    }
  }
  return false;
}

// Append semicolon-separated "x,y;x2,y2" points into the active polyline in pathBuf
bool appendPointList(const char* p, PathBuffer& buf) {
  while (p && *p) {
    while (*p && (*p == ' ' || *p == '\t' || *p == ';')) ++p;
    if (!*p) break;

    char* endX = nullptr;
    const float x = parseFloatRaw(p, &endX);
    if (endX == p || *endX != ',') return false;

    char* endY = nullptr;
    const float y = parseFloatRaw(endX + 1, &endY);
    if (endY == endX + 1) return false;
    if (!isfinite(x) || !isfinite(y)) return false;

    if (!buf.addPoint({x, y})) return false;

    p = endY;
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == ';') ++p;
  }
  return true;
}

#if defined(ESP32)
// Parse polylines formatted as: "x1,y1;x2,y2;x3,y3|x4,y4;x5,y5"
bool parsePaths(const String& raw, PathBuffer& out) {
  out.clear();
  const char* p = raw.c_str();

  while (*p) {
    bool started = false;
    while (*p && *p != '|') {
      while (*p && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ';')) {
        ++p;
      }
      if (!*p || *p == '|') break;

      char* endX = nullptr;
      const float x = parseFloatRaw(p, &endX);
      if (endX == p || *endX != ',') return false;

      char* endY = nullptr;
      const float y = parseFloatRaw(endX + 1, &endY);
      if (endY == endX + 1) return false;
      if (!isfinite(x) || !isfinite(y)) return false;

      if (!started) {
        if (!out.startPoly()) return false;
        started = true;
      }
      if (!out.addPoint({x, y})) return false;

      p = endY;
      while (*p == ' ' || *p == '\t') ++p;
      if (*p == ';') ++p;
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
    settings.drawSpeedMmS = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.drawSpeedMmS);
  }
  if (strcasecmp(key, "travelSpeed") == 0) {
    settings.travelSpeedDegS = parseFloatRaw(val, &end);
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
    settings.link1Mm = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.link1Mm);
  }
  if (strcasecmp(key, "l2") == 0) {
    settings.link2Mm = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.link2Mm);
  }
  if (strcasecmp(key, "j1Min") == 0) {
    settings.j1MinDeg = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.j1MinDeg);
  }
  if (strcasecmp(key, "j1Max") == 0) {
    settings.j1MaxDeg = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.j1MaxDeg);
  }
  if (strcasecmp(key, "j2Min") == 0) {
    settings.j2MinDeg = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.j2MinDeg);
  }
  if (strcasecmp(key, "j2Max") == 0) {
    settings.j2MaxDeg = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.j2MaxDeg);
  }
  if (strcasecmp(key, "j1Home") == 0) {
    settings.j1HomeDeg = parseFloatRaw(val, &end);
    return end != val && isfinite(settings.j1HomeDeg);
  }
  if (strcasecmp(key, "j2Home") == 0) {
    settings.j2HomeDeg = parseFloatRaw(val, &end);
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
    S_PRINTLN("OK: Stopped");
    return;
  }
  if (strcmp(cmd, "PING") == 0) {
    S_PRINTLN("PONG");
    return;
  }
  if (strcmp(cmd, "BOARD") == 0) {
    S_PRINTF("BOARD=%s\n", Config::BOARD_NAME);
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
    S_PRINTF("MODE=%s SSID=%s URL=http://%s/ MDNS=http://%s.local/\n",
             apMode ? "AP" : "STA",
             activeSsid.c_str(),
             activeIp.c_str(),
             Config::MDNS_HOSTNAME);
    return;
  }
#endif

  if (isJobBusy()) {
    S_PRINTLN("ERR: Busy (send STOP to abort)");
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
          S_PRINTF("ERR: Invalid config token '%s' (expected key=value)\n", tok);
          return;
        }
        *eq = '\0';
        if (!applyConfigPair(tok, eq + 1)) {
          S_PRINTF("ERR: Unknown or invalid config key '%s'\n", tok);
          return;
        }
        ++applied;
      }
      if (applied == 0) {
        S_PRINTLN("ERR: Usage: CONFIG SET key=value ...");
        return;
      }
      settings.saveMotionAndPen();
      applySettingsToArm();
      SET_LAST_MSG("Settings saved");
      S_PRINTLN("OK: Settings saved");
      return;
    }
    S_PRINTLN("ERR: Usage: CONFIG [JSON]  or  CONFIG SET key=value ...");
    return;
  }

  if (strcmp(cmd, "PENTEST") == 0) {
    const char* p = args;
    int us = 0;
    if (!parseIntToken(p, us) || us < 500 || us > 2500) {
      S_PRINTLN("ERR: Usage: PENTEST <500..2500>");
      return;
    }
    arm.setPenPulseRaw(us);
    S_PRINTF("OK: Pen pulse %d us\n", us);
    return;
  }

#if defined(ESP32)
  if (strcmp(cmd, "WIFI") == 0) {
    if (strcasecmp(args, "CLEAR") == 0) {
      settings.clearWiFi();
      S_PRINTLN("OK: Wi-Fi cleared, rebooting into AP mode...");
      pendingRebootAt = millis() + 500;
      return;
    }
    char* sep = strchr(args, ' ');
    if (!sep) {
      S_PRINTLN("ERR: Usage: WIFI <ssid> <pass>  or  WIFI CLEAR");
      return;
    }
    *sep = '\0';
    char* pass = sep + 1;
    while (*pass == ' ') ++pass;
    settings.saveWiFi(String(args), String(pass));
    S_PRINTF("OK: Saved Wi-Fi SSID '%s', rebooting...\n", args);
    pendingRebootAt = millis() + 500;
    return;
  }
#endif

  if (strcmp(cmd, "HOME") == 0 || strcmp(cmd, "G28") == 0) {
    resetPendingJob();
    if (strcasecmp(args, "J1") == 0) {
      pendingJob.type = Job::Type::HomeJ1;
      SET_LAST_MSG("Homing J1");
    } else if (strcasecmp(args, "J2") == 0) {
      pendingJob.type = Job::Type::HomeJ2;
      SET_LAST_MSG("Homing J2");
    } else if (*args == '\0') {
      pendingJob.type = Job::Type::HomeAll;
      SET_LAST_MSG("Homing J1 & J2");
    } else {
      S_PRINTLN("ERR: Usage: HOME [J1|J2]");
      return;
    }
    S_PRINTF("QUEUED: %s\n", lastMessage);
    return;
  }
  if (strcmp(cmd, "PARK") == 0) {
    resetPendingJob();
    pendingJob.type = Job::Type::Park;
    SET_LAST_MSG("Parking arm");
    S_PRINTLN("QUEUED: Parking arm");
    return;
  }
  if (strcmp(cmd, "ENABLE") == 0 || strcmp(cmd, "M17") == 0) {
    arm.setEnabled(true);
    SET_LAST_MSG("Motors enabled");
    S_PRINTLN("OK: Motors enabled");
    return;
  }
  if (strcmp(cmd, "DISABLE") == 0 || strcmp(cmd, "M18") == 0 ||
      strcmp(cmd, "M84") == 0) {
    arm.setEnabled(false);
    SET_LAST_MSG("Motors disabled");
    S_PRINTLN("OK: Motors disabled");
    return;
  }
  if (strcmp(cmd, "ZERO") == 0) {
    float j1 = Config::DEFAULT_ZERO_J1_DEG;
    float j2 = Config::DEFAULT_ZERO_J2_DEG;
    if (*args) {
      const char* p = args;
      if (!parseFloatToken(p, j1) || !parseFloatToken(p, j2)) {
        S_PRINTLN("ERR: Usage: ZERO [j1 j2]");
        return;
      }
    }
    if (arm.setZero(j1, j2)) {
      SET_LAST_MSG("Zeroed");
      S_PRINTLN("OK: Zeroed");
    } else {
      S_PRINTLN("ERR: Zero angles out of limits");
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
      S_PRINTLN("ERR: Usage: PEN UP|DOWN");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Pen;
    pendingJob.flag = down;
    if (down) {
      SET_LAST_MSG("Pen down");
    } else {
      SET_LAST_MSG("Pen up");
    }
    S_PRINTF("QUEUED: %s\n", lastMessage);
    return;
  }
  if (strcmp(cmd, "MOVE") == 0 || strcmp(cmd, "LINE") == 0) {
    const char* p = args;
    float x = 0.0f, y = 0.0f;
    if (!parseFloatToken(p, x) || !parseFloatToken(p, y)) {
      S_PRINTLN("ERR: Usage: MOVE|LINE <x> <y>");
      return;
    }
    Joints j{};
    if (!Kinematics::inverse({x, y}, arm.currentJoints(), j)) {
      S_PRINTLN("ERR: Target unreachable");
      return;
    }
    resetPendingJob();
    pendingJob.type = (cmd[0] == 'M') ? Job::Type::Travel : Job::Type::DrawLine;
    pendingJob.a = x;
    pendingJob.b = y;
    if (cmd[0] == 'M') {
      SET_LAST_MSG("Moving");
    } else {
      SET_LAST_MSG("Drawing line");
    }
    S_PRINTF("QUEUED: %s\n", lastMessage);
    return;
  }
  if (strcmp(cmd, "JOG") == 0) {
    const char* p = args;
    float dx = 0.0f, dy = 0.0f;
    if (!parseFloatToken(p, dx) || !parseFloatToken(p, dy)) {
      S_PRINTLN("ERR: Usage: JOG <dx> <dy>");
      return;
    }
    const Vec2 cur = arm.currentPos();
    const Vec2 target{cur.x + dx, cur.y + dy};
    Joints j{};
    if (!Kinematics::inverse(target, arm.currentJoints(), j)) {
      S_PRINTLN("ERR: Jog target unreachable");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Travel;
    pendingJob.a = target.x;
    pendingJob.b = target.y;
    SET_LAST_MSG("Jogging");
    S_PRINTLN("QUEUED: Jogging");
    return;
  }
  if (strcmp(cmd, "G0") == 0 || strcmp(cmd, "G00") == 0 ||
      strcmp(cmd, "G1") == 0 || strcmp(cmd, "G01") == 0) {
    Vec2 target = arm.currentPos();
    const bool hasX = parseGCodeCoord(args, 'X', target.x);
    const bool hasY = parseGCodeCoord(args, 'Y', target.y);
    if (!hasX && !hasY) {
      S_PRINTLN("ERR: Missing X/Y");
      return;
    }
    Joints j{};
    if (!Kinematics::inverse(target, arm.currentJoints(), j)) {
      S_PRINTLN("ERR: Target unreachable");
      return;
    }
    const bool isDraw = (cmd[1] == '1' || (cmd[1] == '0' && cmd[2] == '1'));
    resetPendingJob();
    pendingJob.type = isDraw ? Job::Type::DrawLine : Job::Type::Travel;
    pendingJob.a = target.x;
    pendingJob.b = target.y;
    if (isDraw) {
      SET_LAST_MSG("G1 draw");
    } else {
      SET_LAST_MSG("G0 travel");
    }
    S_PRINTF("QUEUED: %s\n", lastMessage);
    return;
  }
  if (strcmp(cmd, "JOINTS") == 0) {
    const char* p = args;
    float j1 = 0.0f, j2 = 0.0f;
    if (!parseFloatToken(p, j1) || !parseFloatToken(p, j2)) {
      S_PRINTLN("ERR: Usage: JOINTS <j1> <j2>");
      return;
    }
    if (!Kinematics::jointsInLimits({j1, j2})) {
      S_PRINTLN("ERR: Joint angle out of limits");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Joints;
    pendingJob.a = j1;
    pendingJob.b = j2;
    SET_LAST_MSG("Moving joints");
    S_PRINTLN("QUEUED: Moving joints");
    return;
  }
  if (strcmp(cmd, "TEXT") == 0) {
    if (!*args) {
      S_PRINTLN("ERR: Usage: TEXT <message>");
      return;
    }
    resetPendingJob();
    pendingJob.type      = Job::Type::WriteText;
    pendingJob.a         = Config::DEFAULT_TEXT_X;
    pendingJob.b         = Config::DEFAULT_TEXT_Y;
    pendingJob.height    = Config::DEFAULT_CHAR_HEIGHT;
    pendingJob.angle     = 0.0f;
    pendingJob.autoHome  = settings.autoHome;
    pendingJob.parkAfter = settings.parkAfter;
    unescapeTextInto(args, pendingJob.text, sizeof(pendingJob.text));
    SET_LAST_MSG("Writing text");
    S_PRINTLN("QUEUED: Writing text");
    return;
  }
  if (strcmp(cmd, "WRITE") == 0) {
    const char* p = args;
    float x = 0.0f, y = 0.0f, h = 0.0f;
    if (!parseFloatToken(p, x) || !parseFloatToken(p, y) || !parseFloatToken(p, h)) {
      S_PRINTLN("ERR: Usage: WRITE <x> <y> <height> <text>");
      return;
    }
    p = skipSpaces(p);
    if (!*p) {
      S_PRINTLN("ERR: Usage: WRITE <x> <y> <height> <text>");
      return;
    }
    resetPendingJob();
    pendingJob.type      = Job::Type::WriteText;
    pendingJob.a         = x;
    pendingJob.b         = y;
    pendingJob.height    = h;
    pendingJob.angle     = 0.0f;
    pendingJob.autoHome  = settings.autoHome;
    pendingJob.parkAfter = settings.parkAfter;
    unescapeTextInto(p, pendingJob.text, sizeof(pendingJob.text));
    SET_LAST_MSG("Writing text");
    S_PRINTLN("QUEUED: Writing text");
    return;
  }
  if (strcmp(cmd, "WRITEEX") == 0) {
    const char* p = args;
    float x = 0.0f, y = 0.0f, h = 0.0f, angle = 0.0f;
    int ah = 0, pk = 0;
    if (!parseFloatToken(p, x) || !parseFloatToken(p, y) ||
        !parseFloatToken(p, h) || !parseFloatToken(p, angle) ||
        !parseIntToken(p, ah) || !parseIntToken(p, pk)) {
      S_PRINTLN("ERR: Usage: WRITEEX <x> <y> <h> <angle> <autoHome 0|1> <parkAfter 0|1> <text>");
      return;
    }
    p = skipSpaces(p);
    if (!*p) {
      S_PRINTLN("ERR: Text is empty");
      return;
    }
    resetPendingJob();
    pendingJob.type      = Job::Type::WriteText;
    pendingJob.a         = x;
    pendingJob.b         = y;
    pendingJob.height    = h;
    pendingJob.angle     = angle;
    pendingJob.autoHome  = (ah != 0);
    pendingJob.parkAfter = (pk != 0);
    unescapeTextInto(p, pendingJob.text, sizeof(pendingJob.text));
    SET_LAST_MSG("Writing text");
    S_PRINTLN("QUEUED: Writing text");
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
      pathBuf.clear();
      S_PRINTLN("OK: Path buffer cleared");
      return;
    }
    if (strcmp(sub, "POLY") == 0) {
      if (!pathBuf.startPoly()) {
        S_PRINTLN("ERR: Polyline limit reached");
        return;
      }
      S_PRINTLN("OK: Polyline started");
      return;
    }
    if (strcmp(sub, "PT") == 0) {
      float x = 0.0f, y = 0.0f;
      if (!parseFloatToken(rest, x) || !parseFloatToken(rest, y)) {
        S_PRINTLN("ERR: Usage: PATH PT <x> <y>");
        return;
      }
      if (!pathBuf.addPoint({x, y})) {
        S_PRINTLN("ERR: Path point limit reached");
        return;
      }
      S_PRINTLN("OK");
      return;
    }
    if (strcmp(sub, "PTS") == 0) {
      if (pathBuf.polyCount == 0 && !pathBuf.startPoly()) {
        S_PRINTLN("ERR: Polyline limit reached");
        return;
      }
      if (!appendPointList(rest, pathBuf)) {
        S_PRINTLN("ERR: Invalid points or point limit reached");
        return;
      }
      S_PRINTLN("OK");
      return;
    }
    if (strcmp(sub, "RUN") == 0) {
      if (pathBuf.empty()) {
        S_PRINTLN("ERR: Path buffer is empty");
        return;
      }
      int ah = settings.autoHome ? 1 : 0;
      int pk = settings.parkAfter ? 1 : 0;
      if (*rest) {
        if (parseIntToken(rest, ah)) {
          parseIntToken(rest, pk);
        }
      }
      resetPendingJob();
      pendingJob.type      = Job::Type::DrawPaths;
      pendingJob.autoHome  = (ah != 0);
      pendingJob.parkAfter = (pk != 0);
      SET_LAST_MSG("Drawing sketch");
      S_PRINTLN("QUEUED: Drawing sketch");
      return;
    }
    S_PRINTLN("ERR: Usage: PATH BEGIN|POLY|PT|PTS|RUN|CLEAR");
    return;
  }

  if (strcmp(cmd, "GEOM") == 0) {
    if (args[0] == '\0') {
      S_PRINTF(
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
      S_PRINTLN("ERR: Usage: GEOM [l1_mm l2_mm]");
      return;
    }
    settings.link1Mm = l1;
    settings.link2Mm = l2;
    settings.saveMotionAndPen();
    applySettingsToArm();
    S_PRINTF("OK: Saved L1=%.1f mm, L2=%.1f mm\n", settings.link1Mm, settings.link2Mm);
    return;
  }

  S_PRINTLN("ERR: Unknown command (type HELP)");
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
    char buf[JSON_BUF_SIZE];
    formatStatusJson(buf, sizeof(buf));
    server.send(200, "application/json", buf);
  });

  server.on("/config", HTTP_GET, []() {
    char buf[JSON_BUF_SIZE];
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
    SET_LAST_MSG("Settings saved");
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
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    resetPendingJob();
    const String axis = server.arg("axis");
    if (axis == "j1") {
      pendingJob.type = Job::Type::HomeJ1;
      SET_LAST_MSG("Homing J1");
    } else if (axis == "j2") {
      pendingJob.type = Job::Type::HomeJ2;
      SET_LAST_MSG("Homing J2");
    } else {
      pendingJob.type = Job::Type::HomeAll;
      SET_LAST_MSG("Homing J1 & J2");
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/park", HTTP_GET, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Park;
    SET_LAST_MSG("Parking arm");
    server.send(200, "text/plain", "OK");
  });

  server.on("/motors", HTTP_GET, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const bool en = (server.arg("en") != "0");
    arm.setEnabled(en);
    if (en) {
      SET_LAST_MSG("Motors enabled");
    } else {
      SET_LAST_MSG("Motors disabled");
    }
    server.send(200, "text/plain", lastMessage);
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
    SET_LAST_MSG("Zeroed");
    server.send(200, "text/plain", "Zeroed");
  });

  server.on("/pen", HTTP_GET, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Pen;
    pendingJob.flag = (server.arg("down") == "1");
    SET_LAST_MSG(pendingJob.flag ? "Pen down" : "Pen up");
    server.send(200, "text/plain", "OK");
  });

  server.on("/move", HTTP_GET, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const float x = server.arg("x").toFloat();
    const float y = server.arg("y").toFloat();
    const bool draw = (server.arg("draw") == "1");
    Joints j{};
    if (!Kinematics::inverse({x, y}, arm.currentJoints(), j)) {
      server.send(400, "text/plain", "Target unreachable");
      return;
    }
    resetPendingJob();
    pendingJob.type = draw ? Job::Type::DrawLine : Job::Type::Travel;
    pendingJob.a = x;
    pendingJob.b = y;
    SET_LAST_MSG(draw ? "Drawing line" : "Moving");
    server.send(200, "text/plain", "OK");
  });

  server.on("/jog", HTTP_GET, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const float dx = server.arg("dx").toFloat();
    const float dy = server.arg("dy").toFloat();
    const Vec2 cur = arm.currentPos();
    const Vec2 target{cur.x + dx, cur.y + dy};
    Joints j{};
    if (!Kinematics::inverse(target, arm.currentJoints(), j)) {
      server.send(400, "text/plain", "Jog target unreachable");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Travel;
    pendingJob.a = target.x;
    pendingJob.b = target.y;
    SET_LAST_MSG("Jogging");
    server.send(200, "text/plain", "OK");
  });

  server.on("/joints", HTTP_GET, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const float j1 = server.arg("j1").toFloat();
    const float j2 = server.arg("j2").toFloat();
    if (!Kinematics::jointsInLimits({j1, j2})) {
      server.send(400, "text/plain", "Joint angle out of limits");
      return;
    }
    resetPendingJob();
    pendingJob.type = Job::Type::Joints;
    pendingJob.a = j1;
    pendingJob.b = j2;
    SET_LAST_MSG("Moving joints");
    server.send(200, "text/plain", "OK");
  });

  server.on("/write", HTTP_ANY, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    String txt = server.arg("text");
    txt.trim();
    if (txt.isEmpty()) {
      server.send(400, "text/plain", "Text is empty");
      return;
    }
    if (txt.length() > Config::MAX_TEXT_LEN) {
      server.send(400, "text/plain", "Text too long (max 512 chars)");
      return;
    }
    resetPendingJob();
    pendingJob.type      = Job::Type::WriteText;
    pendingJob.a         = server.hasArg("x") ? server.arg("x").toFloat() : Config::DEFAULT_TEXT_X;
    pendingJob.b         = server.hasArg("y") ? server.arg("y").toFloat() : Config::DEFAULT_TEXT_Y;
    pendingJob.height    = server.hasArg("h") ? server.arg("h").toFloat() : Config::DEFAULT_CHAR_HEIGHT;
    pendingJob.angle     = server.hasArg("a") ? server.arg("a").toFloat() : 0.0f;
    pendingJob.autoHome  = server.hasArg("autoHome") ? (server.arg("autoHome") == "1") : settings.autoHome;
    pendingJob.parkAfter = server.hasArg("parkAfter") ? (server.arg("parkAfter") == "1") : settings.parkAfter;
    strncpy(pendingJob.text, txt.c_str(), sizeof(pendingJob.text) - 1);
    pendingJob.text[sizeof(pendingJob.text) - 1] = '\0';
    SET_LAST_MSG("Writing text");
    server.send(200, "text/plain", "OK");
  });

  server.on("/draw", HTTP_POST, []() {
    if (isJobBusy()) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const String raw = server.arg("paths");
    if (raw.isEmpty()) {
      server.send(400, "text/plain", "No paths provided");
      return;
    }
    if (!parsePaths(raw, pathBuf)) {
      pathBuf.clear();
      server.send(400, "text/plain", "Invalid path format or too many points");
      return;
    }
    resetPendingJob();
    pendingJob.type      = Job::Type::DrawPaths;
    pendingJob.autoHome  = server.hasArg("autoHome") ? (server.arg("autoHome") == "1") : settings.autoHome;
    pendingJob.parkAfter = server.hasArg("parkAfter") ? (server.arg("parkAfter") == "1") : settings.parkAfter;
    SET_LAST_MSG("Drawing sketch");
    server.send(200, "text/plain", "OK");
  });

  server.on("/wifi/scan", HTTP_GET, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    const int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/false);
    String json = "[";
    String seen[24];
    int seenCount = 0;
    bool first = true;
    for (int i = 0; i < n; ++i) {
      String ssid = WiFi.SSID(i);
      if (ssid.isEmpty()) continue;
      bool dup = false;
      for (int j = 0; j < seenCount; ++j) {
        if (seen[j] == ssid) { dup = true; break; }
      }
      if (dup) continue;
      if (seenCount < 24) seen[seenCount++] = ssid;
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
    SET_LAST_MSG("Wi-Fi saved, rebooting...");
    server.send(200, "text/plain", "Saved Wi-Fi credentials. Rebooting to connect...");
    pendingRebootAt = millis() + 800;
  });

  server.on("/wifi/forget", HTTP_POST, []() {
    if (busy) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    settings.clearWiFi();
    SET_LAST_MSG("Wi-Fi cleared, rebooting to AP...");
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
    S_PRINTF("Connecting to Wi-Fi '%s'...", settings.wifiSsid.c_str());
    const uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
      delay(250);
      S_PRINT(".");
    }
    S_PRINTLN("");

    if (WiFi.status() == WL_CONNECTED) {
      apMode     = false;
      activeIp   = WiFi.localIP().toString();
      activeSsid = settings.wifiSsid;
      if (MDNS.begin(Config::MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
      }
      S_PRINTF("Wi-Fi connected! Open http://%s/ or http://%s.local/\n",
               activeIp.c_str(), Config::MDNS_HOSTNAME);
      return;
    }
    S_PRINTLN("Wi-Fi connection failed; falling back to AP mode.");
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
  S_PRINTF("AP mode (%s / %s): http://%s/ or http://%s.local/\n",
           Config::AP_SSID, Config::AP_PASS,
           activeIp.c_str(), Config::MDNS_HOSTNAME);
}
#endif

void executePendingJob() {
  busy = true;
  arm.clearStop();
  arm.resetProgress();

  bool ok = false;
  switch (pendingJob.type) {
    case Job::Type::HomeAll:
      ok = arm.home();
      if (ok) {
        SET_LAST_MSG("Homing complete");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Homing failed");
      }
      break;

    case Job::Type::HomeJ1:
      ok = arm.homeJ1();
      if (ok) {
        SET_LAST_MSG("J1 homed");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("J1 homing failed");
      }
      break;

    case Job::Type::HomeJ2:
      ok = arm.homeJ2();
      if (ok) {
        SET_LAST_MSG("J2 homed");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("J2 homing failed");
      }
      break;

    case Job::Type::Park:
      ok = arm.park();
      if (ok) {
        SET_LAST_MSG("Parked");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Park failed");
      }
      break;

    case Job::Type::Pen:
      arm.setPen(pendingJob.flag);
      ok = !arm.isStopRequested();
      if (!ok) {
        SET_LAST_MSG("Stopped");
      } else if (pendingJob.flag) {
        SET_LAST_MSG("Pen down");
      } else {
        SET_LAST_MSG("Pen up");
      }
      break;

    case Job::Type::Travel:
      ok = arm.travelTo({pendingJob.a, pendingJob.b});
      if (ok) {
        SET_LAST_MSG("Move complete");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Move failed");
      }
      break;

    case Job::Type::DrawLine:
      ok = arm.drawTo({pendingJob.a, pendingJob.b});
      if (ok) {
        SET_LAST_MSG("Line complete");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Line unreachable");
      }
      break;

    case Job::Type::Joints:
      ok = arm.moveJoints({pendingJob.a, pendingJob.b});
      if (ok) {
        SET_LAST_MSG("Joints moved");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Joint move failed");
      }
      break;

    case Job::Type::WriteText:
      if (pendingJob.autoHome && !arm.isHomed()) {
        SET_LAST_MSG("Auto-homing before write...");
        if (!arm.home()) {
          ok = false;
          if (arm.isStopRequested()) {
            SET_LAST_MSG("Stopped");
          } else {
            SET_LAST_MSG("Auto-home failed");
          }
          break;
        }
      }
      SET_LAST_MSG("Writing text...");
      ok = arm.writeText(pendingJob.text, pendingJob.a, pendingJob.b,
                         pendingJob.height, pendingJob.angle);
      if (ok && pendingJob.parkAfter && !arm.isStopRequested()) {
        SET_LAST_MSG("Parking after write...");
        arm.park();
      }
      if (ok) {
        SET_LAST_MSG("Write complete");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Text out of reach");
      }
      break;

    case Job::Type::DrawPaths:
      if (pendingJob.autoHome && !arm.isHomed()) {
        SET_LAST_MSG("Auto-homing before draw...");
        if (!arm.home()) {
          ok = false;
          if (arm.isStopRequested()) {
            SET_LAST_MSG("Stopped");
          } else {
            SET_LAST_MSG("Auto-home failed");
          }
          pathBuf.clear();
          break;
        }
      }
      SET_LAST_MSG("Drawing sketch...");
      ok = arm.drawPaths(pathBuf);
      pathBuf.clear();
      if (ok && pendingJob.parkAfter && !arm.isStopRequested()) {
        SET_LAST_MSG("Parking after draw...");
        arm.park();
      }
      if (ok) {
        SET_LAST_MSG("Sketch complete");
      } else if (arm.isStopRequested()) {
        SET_LAST_MSG("Stopped");
      } else {
        SET_LAST_MSG("Sketch out of reach");
      }
      break;

    case Job::Type::None:
      ok = true;
      break;
  }

  pendingJob.type = Job::Type::None;
  busy = false;
  S_PRINTF("%s: %s\n", ok ? "OK" : "ERR", lastMessage);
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
  S_PRINTF("PenWriter ready (%s). Type HELP for commands.\n", Config::BOARD_NAME);
}

void loop() {
  pollIO();

#if defined(ESP32)
  if (pendingRebootAt != 0 && static_cast<int32_t>(millis() - pendingRebootAt) >= 0) {
    ESP.restart();
  }
#endif

  if (!busy && pendingJob.type != Job::Type::None) {
    executePendingJob();
  }

  delay(1);
}
