#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "arm.h"
#include "config.h"
#include "kinematics.h"
#include "web_ui.h"

namespace {

Arm       arm;
WebServer server(80);

struct Job {
  enum class Type : uint8_t {
    None,
    HomeAll,
    HomeJ1,
    HomeJ2,
    Travel,
    DrawLine,
    Joints,
    Pen,
    WriteText
  };
  Type  type      = Type::None;
  float a         = 0.0f;
  float b         = 0.0f;
  float height    = Config::DEFAULT_CHAR_HEIGHT;
  float angle     = 0.0f;
  bool  flag      = false;
  char  text[128] = {};
};

Job    pendingJob;
bool   busy = false;
String lastMessage = "Ready";

char   serialBuf[160];
size_t serialLen = 0;

void printStatus() {
  const Joints j = arm.currentJoints();
  const Vec2   p = arm.currentPos();
  Serial.printf(
      "XY=(%.2f, %.2f) J1=%.2f J2=%.2f PEN=%s MOTORS=%s HOMED=%d SW1=%d SW2=%d STATE=%s MSG=%s\n",
      p.x, p.y, j.j1, j.j2,
      arm.isPenDown() ? "DOWN" : "UP",
      arm.isEnabled() ? "ON" : "OFF",
      arm.isHomed() ? 1 : 0,
      arm.isJ1EndstopHit() ? 1 : 0,
      arm.isJ2EndstopHit() ? 1 : 0,
      busy ? "BUSY" : "IDLE",
      lastMessage.c_str());
}

void printHelp() {
  Serial.println(F(
      "Commands:\n"
      "  HOME [J1|J2]              Home J1 & J2 (or one joint) using endstops (G28)\n"
      "  WRITE <x> <y> <h> <text>  Write text at (x,y) with char height h (mm)\n"
      "  TEXT <text>               Write text at default position/height\n"
      "  MOVE <x> <y>              Pen up + move to (x,y)\n"
      "  LINE <x> <y>              Pen down + draw straight line to (x,y)\n"
      "  JOINTS <j1> <j2>          Move J1 and J2 directly (deg)\n"
      "  PEN UP|DOWN               Raise or lower pen\n"
      "  ZERO [j1 j2]              Set current position as (-90,0) or (j1,j2)\n"
      "  ENABLE | DISABLE          Enable or release stepper drivers\n"
      "  G0/G1 X.. Y.. / G28 / M3 / M5  Basic G-code support\n"
      "  STATUS | STOP | HELP"));
}

bool queueJob(const Job& job, const char* label) {
  if (busy || pendingJob.type != Job::Type::None) return false;
  pendingJob  = job;
  lastMessage = label;
  return true;
}

void triggerStop() {
  arm.requestStop();
  pendingJob.type = Job::Type::None;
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

  if (busy || pendingJob.type != Job::Type::None) {
    Serial.println(F("ERR: Busy (send STOP to abort)"));
    return;
  }

  if (strcmp(cmd, "HOME") == 0 || strcmp(cmd, "G28") == 0) {
    Job job;
    if (strcasecmp(args, "J1") == 0) {
      job.type = Job::Type::HomeJ1;
      queueJob(job, "Homing J1");
    } else if (strcasecmp(args, "J2") == 0) {
      job.type = Job::Type::HomeJ2;
      queueJob(job, "Homing J2");
    } else if (*args == '\0') {
      job.type = Job::Type::HomeAll;
      queueJob(job, "Homing J1 & J2");
    } else {
      Serial.println(F("ERR: Usage: HOME [J1|J2]"));
    }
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
    queueJob(job, down ? "Pen down" : "Pen up");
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
    queueJob(job, cmd[0] == 'M' ? "Moving" : "Drawing line");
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
    queueJob(job, isDraw ? "G1 draw" : "G0 travel");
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
    queueJob(job, "Moving joints");
    return;
  }
  if (strcmp(cmd, "TEXT") == 0) {
    if (!*args) {
      Serial.println(F("ERR: Usage: TEXT <message>"));
      return;
    }
    Job job;
    job.type   = Job::Type::WriteText;
    job.a      = Config::DEFAULT_TEXT_X;
    job.b      = Config::DEFAULT_TEXT_Y;
    job.height = Config::DEFAULT_CHAR_HEIGHT;
    job.angle  = 0.0f;
    strncpy(job.text, args, sizeof(job.text) - 1);
    queueJob(job, "Writing text");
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
    job.type   = Job::Type::WriteText;
    job.a      = x;
    job.b      = y;
    job.height = h;
    job.angle  = 0.0f;
    strncpy(job.text, args + offset, sizeof(job.text) - 1);
    queueJob(job, "Writing text");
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
  server.handleClient();
  pollSerial();
}

String escapeJson(const String& s) {
  String out;
  out.reserve(s.length() + 4);
  for (size_t i = 0; i < s.length(); ++i) {
    const char c = s[i];
    if (c == '"' || c == '\\') out += '\\';
    out += c;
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
    char buf[224];
    snprintf(buf, sizeof(buf),
             "{\"x\":%.2f,\"y\":%.2f,\"j1\":%.2f,\"j2\":%.2f,"
             "\"pen\":%d,\"enabled\":%d,\"homed\":%d,\"sw1\":%d,\"sw2\":%d,"
             "\"busy\":%d,\"msg\":\"%s\"}",
             p.x, p.y, j.j1, j.j2,
             arm.isPenDown() ? 1 : 0,
             arm.isEnabled() ? 1 : 0,
             arm.isHomed() ? 1 : 0,
             arm.isJ1EndstopHit() ? 1 : 0,
             arm.isJ2EndstopHit() ? 1 : 0,
             busy ? 1 : 0,
             escapeJson(lastMessage).c_str());
    server.send(200, "application/json", buf);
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
    if (!queueJob(job, label)) {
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
    if (!queueJob(job, job.flag ? "Pen down" : "Pen up")) {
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
    if (!queueJob(job, draw ? "Drawing line" : "Moving")) {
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
    if (!queueJob(job, "Moving joints")) {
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
    Job job;
    job.type   = Job::Type::WriteText;
    job.a      = server.hasArg("x") ? server.arg("x").toFloat() : Config::DEFAULT_TEXT_X;
    job.b      = server.hasArg("y") ? server.arg("y").toFloat() : Config::DEFAULT_TEXT_Y;
    job.height = server.hasArg("h") ? server.arg("h").toFloat() : Config::DEFAULT_CHAR_HEIGHT;
    job.angle  = server.hasArg("a") ? server.arg("a").toFloat() : 0.0f;
    strncpy(job.text, txt.c_str(), sizeof(job.text) - 1);
    if (!queueJob(job, "Writing text")) {
      server.send(409, "text/plain", "Busy");
      return;
    }
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

void setupWiFi() {
  if (Config::WIFI_SSID[0] != '\0') {
    WiFi.mode(WIFI_STA);
    WiFi.begin(Config::WIFI_SSID, Config::WIFI_PASS);
    const uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 8000) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print(F("WiFi connected: http://"));
      Serial.println(WiFi.localIP());
      return;
    }
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(Config::AP_SSID, Config::AP_PASS);
  Serial.print(F("AP mode ("));
  Serial.print(Config::AP_SSID);
  Serial.print(F("): http://"));
  Serial.println(WiFi.softAPIP());
}

void executeJob(const Job& job) {
  busy = true;
  arm.clearStop();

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
      ok = arm.writeText(job.text, job.a, job.b, job.height, job.angle);
      lastMessage = ok ? "Write complete"
                       : (arm.isStopRequested() ? "Stopped" : "Text out of reach");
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
  arm.begin(pollIO);
  setupWiFi();
  setupWeb();
  Serial.println(F("PenWriter ready. Type HELP for commands."));
}

void loop() {
  pollIO();

  if (!busy && pendingJob.type != Job::Type::None) {
    const Job job = pendingJob;
    pendingJob.type = Job::Type::None;
    executeJob(job);
  }

  delay(1);
}
