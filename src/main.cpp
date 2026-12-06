#include <Arduino.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <WiFi.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

#include "arm.h"
#include "config.h"
#include "kinematics.h"
#include "settings.h"
#include "web_ui.h"

namespace {

Arm             arm;
RuntimeSettings settings;
WebServer       server(80);
DNSServer       dnsServer;

bool     apMode          = false;
String   activeIp        = "0.0.0.0";
String   activeSsid      = "";
uint32_t pendingRebootAt = 0;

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
  String                         text;
  std::vector<std::vector<Vec2>> paths;
};

Job    pendingJob;
bool   busy = false;
String lastMessage = "Ready";

char   serialBuf[256];
size_t serialLen = 0;

void applySettingsToArm() {
  arm.setPenConfig(settings.penUpUs, settings.penDownUs, settings.penSettleMs);
  arm.setSpeedConfig(settings.drawSpeedMmS, settings.travelSpeedDegS);
}

void printStatus() {
  const Joints j = arm.currentJoints();
  const Vec2   p = arm.currentPos();
  Serial.printf(
      "XY=(%.2f, %.2f) J1=%.2f J2=%.2f PEN=%s MOTORS=%s HOMED=%d SW1=%d SW2=%d STATE=%s IP=%s MSG=%s\n",
      p.x, p.y, j.j1, j.j2,
      arm.isPenDown() ? "DOWN" : "UP",
      arm.isEnabled() ? "ON" : "OFF",
      arm.isHomed() ? 1 : 0,
      arm.isJ1EndstopHit() ? 1 : 0,
      arm.isJ2EndstopHit() ? 1 : 0,
      busy ? "BUSY" : "IDLE",
      activeIp.c_str(),
      lastMessage.c_str());
}

void printHelp() {
  Serial.println(F(
      "Commands:\n"
      "  HOME [J1|J2]              Home J1 & J2 (or one joint) using endstops (G28)\n"
      "  PARK                      Lift pen and move arm to park pose\n"
      "  WRITE <x> <y> <h> <text>  Write text at (x,y) with char height h (mm)\n"
      "  TEXT <text>               Write text at default position/height\n"
      "  MOVE <x> <y>              Pen up + move to (x,y)\n"
      "  LINE <x> <y>              Pen down + draw straight line to (x,y)\n"
      "  JOINTS <j1> <j2>          Move J1 and J2 directly (deg)\n"
      "  PEN UP|DOWN               Raise or lower pen\n"
      "  ZERO [j1 j2]              Set current position as (-90,0) or (j1,j2)\n"
      "  ENABLE | DISABLE          Enable or release stepper drivers\n"
      "  WIFI <ssid> <pass>        Save Wi-Fi credentials & reboot\n"
      "  WIFI CLEAR                Clear saved Wi-Fi & reboot into AP mode\n"
      "  IP                        Show network mode, IP, and mDNS URL\n"
      "  G0/G1 X.. Y.. / G28 / M3 / M5  Basic G-code support\n"
      "  STATUS | STOP | HELP"));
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
      if (end != p + 1) {
        out = val;
        return true;
      }
    }
  }
  return false;
}

// Parse polylines formatted as: "x1,y1;x2,y2;x3,y3|x4,y4;x5,y5"
bool parsePaths(const String& raw, std::vector<std::vector<Vec2>>& out) {
  out.clear();
  const char* p = raw.c_str();
  size_t totalPts = 0;
  constexpr size_t kMaxPoints = 1500;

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

      if (++totalPts > kMaxPoints) return false;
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
    Serial.println(F("OK: Stopped"));
    return;
  }
  if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "?") == 0) {
    printStatus();
    return;
  }
  if (strcmp(cmd, "HELP") == 0) {
    printHelp();
    return;
  }
  if (strcmp(cmd, "IP") == 0) {
    Serial.printf("MODE=%s SSID=%s URL=http://%s/ MDNS=http://%s.local/\n",
                  apMode ? "AP" : "STA",
                  activeSsid.c_str(),
                  activeIp.c_str(),
                  Config::MDNS_HOSTNAME);
    return;
  }

  if (busy || pendingJob.type != Job::Type::None) {
    Serial.println(F("ERR: Busy (send STOP to abort)"));
    return;
  }

  if (strcmp(cmd, "WIFI") == 0) {
    if (strcasecmp(args, "CLEAR") == 0) {
      settings.clearWiFi();
      Serial.println(F("OK: Wi-Fi cleared, rebooting into AP mode..."));
      pendingRebootAt = millis() + 500;
      return;
    }
    char* sep = strchr(args, ' ');
    if (!sep) {
      Serial.println(F("ERR: Usage: WIFI <ssid> <pass>  or  WIFI CLEAR"));
      return;
    }
    *sep = '\0';
    char* pass = sep + 1;
    while (*pass == ' ') ++pass;
    settings.saveWiFi(String(args), String(pass));
    Serial.printf("OK: Saved Wi-Fi SSID '%s', rebooting...\n", args);
    pendingRebootAt = millis() + 500;
    return;
  }

  if (strcmp(cmd, "HOME") == 0 || strcmp(cmd, "G28") == 0) {
    Job job;
    if (strcasecmp(args, "J1") == 0) {
      job.type = Job::Type::HomeJ1;
      queueJob(std::move(job), "Homing J1");
    } else if (strcasecmp(args, "J2") == 0) {
      job.type = Job::Type::HomeJ2;
      queueJob(std::move(job), "Homing J2");
    } else if (*args == '\0') {
      job.type = Job::Type::HomeAll;
      queueJob(std::move(job), "Homing J1 & J2");
    } else {
      Serial.println(F("ERR: Usage: HOME [J1|J2]"));
    }
    return;
  }
  if (strcmp(cmd, "PARK") == 0) {
    Job job;
    job.type = Job::Type::Park;
    queueJob(std::move(job), "Parking arm");
    return;
  }
  if (strcmp(cmd, "ENABLE") == 0 || strcmp(cmd, "M17") == 0) {
    arm.setEnabled(true);
    lastMessage = "Motors enabled";
    Serial.println(F("OK: Motors enabled"));
    return;
  }
  if (strcmp(cmd, "DISABLE") == 0 || strcmp(cmd, "M18") == 0 ||
      strcmp(cmd, "M84") == 0) {
    arm.setEnabled(false);
    lastMessage = "Motors disabled";
    Serial.println(F("OK: Motors disabled"));
    return;
  }
  if (strcmp(cmd, "ZERO") == 0) {
    float j1 = Config::DEFAULT_ZERO_J1_DEG;
    float j2 = Config::DEFAULT_ZERO_J2_DEG;
    if (*args) {
      if (sscanf(args, "%f %f", &j1, &j2) != 2) {
        Serial.println(F("ERR: Usage: ZERO [j1 j2]"));
        return;
      }
    }
    if (arm.setZero(j1, j2)) {
      lastMessage = "Zeroed";
      Serial.println(F("OK: Zeroed"));
    } else {
      Serial.println(F("ERR: Zero angles out of limits"));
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
      Serial.println(F("ERR: Usage: PEN UP|DOWN"));
      return;
    }
    Job job;
    job.type = Job::Type::Pen;
    job.flag = down;
    queueJob(std::move(job), down ? "Pen down" : "Pen up");
    return;
  }
  if (strcmp(cmd, "MOVE") == 0 || strcmp(cmd, "LINE") == 0) {
    float x = 0.0f, y = 0.0f;
    if (sscanf(args, "%f %f", &x, &y) != 2) {
      Serial.println(F("ERR: Usage: MOVE|LINE <x> <y>"));
      return;
    }
    Job job;
    job.type = (cmd[0] == 'M') ? Job::Type::Travel : Job::Type::DrawLine;
    job.a = x;
    job.b = y;
    queueJob(std::move(job), cmd[0] == 'M' ? "Moving" : "Drawing line");
    return;
  }
  if (strcmp(cmd, "G0") == 0 || strcmp(cmd, "G00") == 0 ||
      strcmp(cmd, "G1") == 0 || strcmp(cmd, "G01") == 0) {
    Vec2 target = arm.currentPos();
    const bool hasX = parseGCodeCoord(args, 'X', target.x);
    const bool hasY = parseGCodeCoord(args, 'Y', target.y);
    if (!hasX && !hasY) {
      Serial.println(F("ERR: Missing X/Y"));
      return;
    }
    const bool isDraw = (cmd[1] == '1' || (cmd[1] == '0' && cmd[2] == '1'));
    Job job;
    job.type = isDraw ? Job::Type::DrawLine : Job::Type::Travel;
    job.a = target.x;
    job.b = target.y;
    queueJob(std::move(job), isDraw ? "G1 draw" : "G0 travel");
    return;
  }
  if (strcmp(cmd, "JOINTS") == 0) {
    float j1 = 0.0f, j2 = 0.0f;
    if (sscanf(args, "%f %f", &j1, &j2) != 2) {
      Serial.println(F("ERR: Usage: JOINTS <j1> <j2>"));
      return;
    }
    Job job;
    job.type = Job::Type::Joints;
    job.a = j1;
    job.b = j2;
    queueJob(std::move(job), "Moving joints");
    return;
  }
  if (strcmp(cmd, "TEXT") == 0) {
    if (!*args) {
      Serial.println(F("ERR: Usage: TEXT <message>"));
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
    job.text      = String(args);
    queueJob(std::move(job), "Writing text");
    return;
  }
  if (strcmp(cmd, "WRITE") == 0) {
    float x = 0.0f, y = 0.0f, h = 0.0f;
    int offset = 0;
    if (sscanf(args, "%f %f %f %n", &x, &y, &h, &offset) < 3 ||
        args[offset] == '\0') {
      Serial.println(F("ERR: Usage: WRITE <x> <y> <height> <text>"));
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
    job.text      = String(args + offset);
    queueJob(std::move(job), "Writing text");
    return;
  }

  Serial.println(F("ERR: Unknown command (type HELP)"));
}

void pollSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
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
  if (apMode) {
    dnsServer.processNextRequest();
  }
  server.handleClient();
  pollSerial();
}

String escapeJson(const String& s) {
  String out;
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); ++i) {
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

void setupWeb() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", WEB_UI_HTML);
  });

  server.on("/status", HTTP_GET, []() {
    const Joints j = arm.currentJoints();
    const Vec2   p = arm.currentPos();
    char buf[384];
    snprintf(buf, sizeof(buf),
             "{\"x\":%.2f,\"y\":%.2f,\"j1\":%.2f,\"j2\":%.2f,"
             "\"pen\":%d,\"enabled\":%d,\"homed\":%d,\"sw1\":%d,\"sw2\":%d,"
             "\"busy\":%d,\"progDone\":%u,\"progTotal\":%u,"
             "\"wifiMode\":\"%s\",\"ip\":\"%s\",\"ssid\":\"%s\",\"host\":\"%s.local\","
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
             apMode ? "AP" : "STA",
             escapeJson(activeIp).c_str(),
             escapeJson(activeSsid).c_str(),
             Config::MDNS_HOSTNAME,
             escapeJson(lastMessage).c_str());
    server.send(200, "application/json", buf);
  });

  server.on("/config", HTTP_GET, []() {
    char buf[320];
    snprintf(buf, sizeof(buf),
             "{\"penUpUs\":%d,\"penDownUs\":%d,\"penSettleMs\":%u,"
             "\"drawSpeed\":%.1f,\"travelSpeed\":%.1f,"
             "\"autoHome\":%d,\"parkAfter\":%d,"
             "\"l1\":%.1f,\"l2\":%.1f,"
             "\"j1Min\":%.1f,\"j1Max\":%.1f,\"j2Min\":%.1f,\"j2Max\":%.1f}",
             settings.penUpUs,
             settings.penDownUs,
             static_cast<unsigned>(settings.penSettleMs),
             settings.drawSpeedMmS,
             settings.travelSpeedDegS,
             settings.autoHome ? 1 : 0,
             settings.parkAfter ? 1 : 0,
             Config::LINK1_MM,
             Config::LINK2_MM,
             Config::J1_MIN_DEG,
             Config::J1_MAX_DEG,
             Config::J2_MIN_DEG,
             Config::J2_MAX_DEG);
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
    job.text      = txt;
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
    Serial.printf("Connecting to Wi-Fi '%s'...", settings.wifiSsid.c_str());
    const uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
      delay(250);
      Serial.print('.');
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
      apMode     = false;
      activeIp   = WiFi.localIP().toString();
      activeSsid = settings.wifiSsid;
      if (MDNS.begin(Config::MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
      }
      Serial.printf("Wi-Fi connected! Open http://%s/ or http://%s.local/\n",
                    activeIp.c_str(), Config::MDNS_HOSTNAME);
      return;
    }
    Serial.println(F("Wi-Fi connection failed; falling back to AP mode."));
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
  Serial.printf("AP mode (%s / %s): http://%s/ or http://%s.local/\n",
                Config::AP_SSID, Config::AP_PASS,
                activeIp.c_str(), Config::MDNS_HOSTNAME);
}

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
  Serial.printf("%s: %s\n", ok ? "OK" : "ERR", lastMessage.c_str());
}

}  // namespace

void setup() {
  Serial.begin(115200);
  settings.load();
  applySettingsToArm();
  arm.begin(pollIO);
  setupWiFi();
  setupWeb();
  Serial.println(F("PenWriter ready. Type HELP for commands."));
}

void loop() {
  pollIO();

  if (pendingRebootAt != 0 && static_cast<int32_t>(millis() - pendingRebootAt) >= 0) {
    ESP.restart();
  }

  if (!busy && pendingJob.type != Job::Type::None) {
    Job job = std::move(pendingJob);
    pendingJob.type = Job::Type::None;
    pendingJob.paths.clear();
    executeJob(job);
  }

  delay(1);
}
