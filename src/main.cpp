
#include <WiFi.h>
#include <WebServer.h>
#include <AccelStepper.h>
#include <ESP32Servo.h>
#include <math.h>

// ================= WIFI =================

const char* WIFI_SSID = "YOUR_WIFI";
const char* WIFI_PASS = "YOUR_PASSWORD";

WebServer server(80);

// ================= PIN CONFIG =================

// TMC2209 STEP / DIR
#define X_STEP 26
#define X_DIR  27

#define Y_STEP 25
#define Y_DIR  33

#define J1_STEP 19
#define J1_DIR  21

#define J2_STEP 22
#define J2_DIR  23

#define DRIVER_EN 13

// Endstops
#define X_ENDSTOP 16
#define Y_ENDSTOP 17

// Pen servo
#define PEN_SERVO 18

// ================= MACHINE CONFIG =================

// Gantry dimensions
float GANTRY_X = 400;
float GANTRY_Y = 0;

// Arm dimensions
float LINK1 = 180;
float LINK2 = 180;

// Arm mounting offset
float BASE_X = 0;
float BASE_Y = 0;

// Joint limits
float J1_MIN = -150;
float J1_MAX = 150;

float J2_MIN = -160;
float J2_MAX = 160;

// Motor calibration
float FULL_STEPS = 200;
float MICROSTEPS = 16;

float BELT_PITCH = 2;
float PULLEY_TEETH = 20;

float J1_RATIO = 1;
float J2_RATIO = 1;

// Motion limits
float GANTRY_SPEED = 80;
float GANTRY_ACCEL = 250;

float JOINT_SPEED = 90;
float JOINT_ACCEL = 300;

// Pen servo
int PEN_UP = 1000;
int PEN_DOWN = 1800;

// ================= MOTORS =================

AccelStepper X(AccelStepper::DRIVER, X_STEP, X_DIR);
AccelStepper Y(AccelStepper::DRIVER, Y_STEP, Y_DIR);

AccelStepper J1(AccelStepper::DRIVER, J1_STEP, J1_DIR);
AccelStepper J2(AccelStepper::DRIVER, J2_STEP, J2_DIR);

Servo pen;

// ================= STATE =================

float gx = 0;
float gy = 0;

float angle1 = 0;
float angle2 = 0;

bool homed = false;
bool jointZeroed = false;
bool penDown = false;
bool stopMotion = false;

// ================= CALIBRATION =================

float stepsPerMM() {
  return (FULL_STEPS * MICROSTEPS) /
         (BELT_PITCH * PULLEY_TEETH);
}

float stepsPerDegree(float ratio) {
  return FULL_STEPS * MICROSTEPS * ratio / 360.0;
}

long mmSteps(float mm) {
  return lround(mm * stepsPerMM());
}

long angleSteps(float angle, float ratio) {
  return lround(angle * stepsPerDegree(ratio));
}

// ================= PEN =================

void setPen(bool down) {
  penDown = down;
  pen.writeMicroseconds(down ? PEN_DOWN : PEN_UP);
}

// ================= EMERGENCY STOP =================

void emergencyStop() {
  stopMotion = true;

  X.stop();
  Y.stop();
  J1.stop();
  J2.stop();

  setPen(false);

  homed = false;
  jointZeroed = false;
}

// ================= MOTION EXECUTOR =================

bool executeMotion() {

  unsigned long start = millis();

  while (
    X.distanceToGo() ||
    Y.distanceToGo() ||
    J1.distanceToGo() ||
    J2.distanceToGo()
  ) {

    server.handleClient();

    if (stopMotion || millis() - start > 30000) {
      X.stop();
      Y.stop();
      J1.stop();
      J2.stop();

      while (
        X.isRunning() ||
        Y.isRunning() ||
        J1.isRunning() ||
        J2.isRunning()
      ) {
        X.run();
        Y.run();
        J1.run();
        J2.run();
        server.handleClient();
      }

      return false;
    }

    X.run();
    Y.run();
    J1.run();
    J2.run();
  }

  return true;
}

// ================= GANTRY MOVEMENT =================

bool moveGantry(float x, float y) {

  if (!homed) return false;

  if (x < 0 || x > GANTRY_X ||
      y < 0 || y > GANTRY_Y) {
    return false;
  }

  X.setMaxSpeed(GANTRY_SPEED * stepsPerMM());
  X.setAcceleration(GANTRY_ACCEL * stepsPerMM());

  Y.setMaxSpeed(GANTRY_SPEED * stepsPerMM());
  Y.setAcceleration(GANTRY_ACCEL * stepsPerMM());

  X.moveTo(mmSteps(x));
  Y.moveTo(mmSteps(y));

  if (!executeMotion()) return false;

  gx = x;
  gy = y;

  return true;
}

// ================= JOINT MOVEMENT =================

bool moveJoints(float a, float b) {

  if (!jointZeroed) return false;

  if (a < J1_MIN || a > J1_MAX ||
      b < J2_MIN || b > J2_MAX) {
    return false;
  }

  J1.setMaxSpeed(JOINT_SPEED * stepsPerDegree(J1_RATIO));
  J2.setMaxSpeed(JOINT_SPEED * stepsPerDegree(J2_RATIO));

  J1.setAcceleration(JOINT_ACCEL * stepsPerDegree(J1_RATIO));
  J2.setAcceleration(JOINT_ACCEL * stepsPerDegree(J2_RATIO));

  J1.moveTo(angleSteps(a, J1_RATIO));
  J2.moveTo(angleSteps(b, J2_RATIO));

  if (!executeMotion()) return false;

  angle1 = a;
  angle2 = b;

  return true;
}

// ================= FORWARD KINEMATICS =================

void forwardKinematics(float &x, float &y) {

  float a = radians(angle1);
  float b = radians(angle1 + angle2);

  x = gx + BASE_X +
      LINK1 * cos(a) +
      LINK2 * cos(b);

  y = gy + BASE_Y +
      LINK1 * sin(a) +
      LINK2 * sin(b);
}

// ================= INVERSE KINEMATICS =================

bool inverseKinematics(float x, float y,
                       float &a1, float &a2) {

  float dx = x - gx - BASE_X;
  float dy = y - gy - BASE_Y;

  float d2 = dx * dx + dy * dy;

  float c2 = (d2 - LINK1 * LINK1 -
              LINK2 * LINK2) /
             (2 * LINK1 * LINK2);

  if (c2 < -1 || c2 > 1) return false;

  // Select elbow configuration.
  float elbow = -1;

  float b = elbow * acos(c2);

  float a = atan2(dy, dx) -
      atan2(LINK2 * sin(b),
            LINK1 + LINK2 * cos(b));

  a1 = degrees(a);
  a2 = degrees(b);

  if (a1 < J1_MIN || a1 > J1_MAX ||
      a2 < J2_MIN || a2 > J2_MAX) {
    return false;
  }

  return true;
}

// ================= PEN TIP MOVEMENT =================

bool moveTip(float x, float y) {

  float a, b;

  if (!inverseKinematics(x, y, a, b)) {
    return false;
  }

  return moveJoints(a, b);
}

// ================= HOMING =================

bool homeX() {

  pinMode(X_ENDSTOP, INPUT_PULLUP);

  X.setMaxSpeed(20 * stepsPerMM());
  X.setAcceleration(100 * stepsPerMM());

  X.setSpeed(-20 * stepsPerMM());

  unsigned long start = millis();

  while (digitalRead(X_ENDSTOP) == HIGH) {

    server.handleClient();

    if (stopMotion || millis() - start > 30000)
      return false;

    X.runSpeed();
  }

  X.setCurrentPosition(0);

  // Back off from endstop.
  X.moveTo(mmSteps(5));

  while (X.distanceToGo()) {
    X.run();
    server.handleClient();
    if (stopMotion) return false;
  }

  X.setCurrentPosition(0);
  gx = 0;

  return true;
}

void homeMachine() {

  stopMotion = false;
  setPen(false);

  if (homeX()) {
    homed = true;
  } else {
    homed = false;
  }
}

// ================= WEB INTERFACE =================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
body {
 background:#111923;
 color:white;
 font-family:Arial;
 padding:20px;
}
button,input,textarea {
 padding:10px;
 margin:5px;
 border-radius:6px;
}
button {
 background:#1976bd;
 color:white;
 border:0;
}
section {
 background:#202d3c;
 padding:15px;
 margin:12px 0;
 border-radius:10px;
}
</style>
</head>
<body>

<h2>Robotic Writing Arm</h2>

<section>
<h3>Homing</h3>
<button onclick="send('/home')">Home machine</button>
<button onclick="send('/stop')">EMERGENCY STOP</button>
</section>

<section>
<h3>Gantry</h3>
X <input id="gx" type="number" value="0">
Y <input id="gy" type="number" value="0">
<button onclick="send('/gantry?x='+gx.value+'&y='+gy.value)">
Move gantry
</button>
</section>

<section>
<h3>Arm joints</h3>
J1 <input id="j1" type="number" value="0">
J2 <input id="j2" type="number" value="0">
<button onclick="send('/joints?a='+j1.value+'&b='+j2.value)">
Move joints
</button>
</section>

<section>
<h3>Pen</h3>
<button onclick="send('/pen?down=0')">Pen up</button>
<button onclick="send('/pen?down=1')">Pen down</button>
</section>

<section>
<h3>Pen tip coordinates</h3>
X <input id="tx" type="number" value="200">
Y <input id="ty" type="number" value="150">
<button onclick="send('/tip?x='+tx.value+'&y='+ty.value)">
Move tip
</button>
</section>

<section>
<h3>Position</h3>
<button onclick="updateStatus()">Refresh</button>
<p id="status">Waiting...</p>
</section>

<script>
async function send(url) {
  try {
    let r = await fetch(url);
    document.getElementById('status').innerText =
      await r.text();
  } catch(e) {
    document.getElementById('status').innerText = e;
  }
}
async function updateStatus() {
  send('/status');
}
</script>
</body>
</html>
)rawliteral";

// ================= ROUTES =================

void setupWeb() {

  server.on("/", []() {
    server.send(200, "text/html", webpage);
  });

  server.on("/home", []() {
    homeMachine();
    server.send(200, "text/plain",
      homed ? "Homing complete" : "Homing failed");
  });

  server.on("/stop", []() {
    emergencyStop();
    server.send(200, "text/plain", "STOPPED");
  });

  server.on("/gantry", []() {

    bool ok = moveGantry(
      server.arg("x").toFloat(),
      server.arg("y").toFloat()
    );

    server.send(ok ? 200 : 400, "text/plain",
      ok ? "Gantry moved" : "Movement rejected");
  });

  server.on("/joints", []() {

    bool ok = moveJoints(
      server.arg("a").toFloat(),
      server.arg("b").toFloat()
    );

    server.send(ok ? 200 : 400, "text/plain",
      ok ? "Joints moved" : "Movement rejected");
  });

  server.on("/tip", []() {

    bool ok = moveTip(
      server.arg("x").toFloat(),
      server.arg("y").toFloat()
    );

    server.send(ok ? 200 : 400, "text/plain",
      ok ? "Pen tip moved" : "Target unreachable");
  });

  server.on("/pen", []() {
    setPen(server.arg("down") == "1");
    server.send(200, "text/plain",
      penDown ? "Pen down" : "Pen up");
  });

  server.on("/status", []() {

    float x, y;
    forwardKinematics(x, y);

    String s = "Gantry: " + String(gx) +
      " mm | J1: " + String(angle1) +
      " | J2: " + String(angle2) +
      " | Tip: " + String(x) + ", " +
      String(y) +
      " | Homed: " + String(homed);

    server.send(200, "text/plain", s);
  });

  server.begin();
}

// ================= SETUP =================

void setup() {

  Serial.begin(115200);

  pinMode(DRIVER_EN, OUTPUT);
  digitalWrite(DRIVER_EN, LOW);

  X.setMinPulseWidth(3);
  Y.setMinPulseWidth(3);
  J1.setMinPulseWidth(3);
  J2.setMinPulseWidth(3);

  pen.setPeriodHertz(50);
  pen.attach(PEN_SERVO, 500, 2500);

  setPen(false);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long start = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - start < 12000) {
    delay(300);
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(WiFi.localIP());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("PenRobot", "12345678");
    Serial.println("Connect to 192.168.4.1");
  }

  setupWeb();
}

// ================= LOOP =================

void loop() {
  server.handleClient();
  delay(1);
}
