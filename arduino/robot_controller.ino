/*
 * robot_controller.ino - Kontroler Arduino Uno untuk UAS AI for Robotics
 *
 * Pin:
 *   Servo PAN  (bawah) : D10
 *   Servo TILT (atas)  : D11
 *   KY-008 laser       : D9  -> dikendalikan perintah "laser" (on/off).
 *                             Otomatis dimatikan saat E-STOP / watchdog.
 *
 * Komunikasi: USB Serial 115200 baud, satu perintah JSON per baris.
 *
 * Perintah dari Jetson:
 *   {"cmd":"ping"}                          -> ack "pong"
 *   {"cmd":"hold"}                          -> tahan posisi, reset watchdog
 *   {"cmd":"pan_tilt","pan":90.0,"tilt":90.0}
 *   {"cmd":"laser","on":1}                  -> laser ON (0 = OFF)
 *   {"cmd":"center"}                        -> kembali ke posisi tengah
 *   {"cmd":"estop"}                         -> emergency stop (terkunci)
 *   {"cmd":"reset"}                         -> lepas kunci estop
 *
 * Balasan Arduino:
 *   {"status":"ok","pan":90.0,"tilt":90.0,"estop":0,"watchdog":0,"laser":0}
 *   {"ack":"pan_tilt"} / {"event":"error","msg":"..."} / {"event":"ready",...}
 *
 * Keamanan:
 *   - Sudut divalidasi terhadap batas aman (PAN 30..150, TILT 45..135).
 *   - Watchdog 1500 ms: bila tidak ada perintah valid, gerakan dibekukan di
 *     posisi saat ini dan laser dimatikan.
 *   - Emergency stop membekukan servo dan mengunci sampai perintah reset.
 */

#include <Servo.h>

// --------------------------- Konfigurasi pin --------------------------------
const uint8_t PIN_SERVO_PAN  = 10;
const uint8_t PIN_SERVO_TILT = 11;
const uint8_t PIN_LASER      = 9;   // KY-008, dikendalikan perintah laser

// --------------------------- Batas sudut aman -------------------------------
const float PAN_MIN  = 30.0;
const float PAN_MAX  = 150.0;
const float PAN_CENTER  = 90.0;
const float TILT_MIN = 45.0;
const float TILT_MAX = 135.0;
const float TILT_CENTER = 90.0;

// --------------------------- Parameter gerak -------------------------------
const unsigned long WATCHDOG_MS      = 1500;  // ms tanpa perintah -> freeze
const unsigned long STATUS_MS        = 300;   // ms periode status
const unsigned long STEP_INTERVAL_MS = 20;    // ms antar langkah gerak
const float STEP_DEG                 = 1.0;   // derajat per langkah (~50 deg/s)
const unsigned int MAX_LINE_LEN      = 160;

Servo servoPan;
Servo servoTilt;

float panTarget  = PAN_CENTER;
float tiltTarget = TILT_CENTER;
float panNow     = PAN_CENTER;
float tiltNow    = TILT_CENTER;

unsigned long lastCmdMs    = 0;
unsigned long lastStatusMs = 0;
unsigned long lastStepMs   = 0;

bool estopActive    = false;
bool watchdogActive = false;
bool laserOn        = false;

String lineBuf = "";

// --------------------------- Util JSON sederhana ----------------------------
bool takeString(const String &json, const char *key, String &out) {
  String pattern = String("\"") + key + "\"";
  int pos = json.indexOf(pattern);
  if (pos < 0) return false;
  pos = json.indexOf(':', pos + pattern.length());
  if (pos < 0) return false;
  int start = json.indexOf('"', pos + 1);
  if (start < 0) return false;
  int end = json.indexOf('"', start + 1);
  if (end < 0) return false;
  out = json.substring(start + 1, end);
  return true;
}

bool takeNumber(const String &json, const char *key, float &out) {
  String pattern = String("\"") + key + "\"";
  int pos = json.indexOf(pattern);
  if (pos < 0) return false;
  pos = json.indexOf(':', pos + pattern.length());
  if (pos < 0) return false;
  pos++;
  while (pos < (int)json.length() && isspace((unsigned char)json.charAt(pos))) pos++;
  int start = pos;
  while (pos < (int)json.length()) {
    char c = json.charAt(pos);
    if ((c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+' ||
        c == 'e' || c == 'E') {
      pos++;
    } else {
      break;
    }
  }
  if (pos == start) return false;
  String num = json.substring(start, pos);
  double val = atof(num.c_str());
  if (!isfinite(val)) return false;
  out = (float)val;
  return true;
}

void sendStatus() {
  Serial.print(F("{\"status\":\"ok\",\"pan\":"));
  Serial.print(panNow, 1);
  Serial.print(F(",\"tilt\":"));
  Serial.print(tiltNow, 1);
  Serial.print(F(",\"estop\":"));
  Serial.print(estopActive ? 1 : 0);
  Serial.print(F(",\"watchdog\":"));
  Serial.print(watchdogActive ? 1 : 0);
  Serial.print(F(",\"laser\":"));
  Serial.print(laserOn ? 1 : 0);
  Serial.println(F("}"));
}

void sendAck(const char *cmd) {
  Serial.print(F("{\"ack\":\""));
  Serial.print(cmd);
  Serial.println(F("\"}"));
}

void sendError(const char *msg) {
  Serial.print(F("{\"event\":\"error\",\"msg\":\""));
  Serial.print(msg);
  Serial.println(F("\"}"));
}

void freezeServo() {
  panTarget  = panNow;
  tiltTarget = tiltNow;
}

// --------------------------- Proses perintah --------------------------------
void processCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (!(line.startsWith("{") && line.endsWith("}"))) {
    sendError("format JSON tidak valid");
    return;
  }

  String cmd;
  if (!takeString(line, "cmd", cmd)) {
    sendError("field cmd tidak ada");
    return;
  }

  if (cmd == "ping") {
    sendAck("pong");
    return;
  }

  if (cmd == "hold") {
    lastCmdMs = millis();
    watchdogActive = false;
    sendAck("hold");
    return;
  }

  if (cmd == "estop") {
    estopActive = true;
    laserOn = false;
    freezeServo();
    digitalWrite(PIN_LASER, LOW);
    sendAck("estop");
    sendStatus();
    return;
  }

  if (cmd == "reset") {
    estopActive = false;
    watchdogActive = false;
    lastCmdMs = millis();
    sendAck("reset");
    sendStatus();
    return;
  }

  if (cmd == "center") {
    if (estopActive) {
      sendError("estop aktif");
      return;
    }
    panTarget = PAN_CENTER;
    tiltTarget = TILT_CENTER;
    lastCmdMs = millis();
    watchdogActive = false;
    sendAck("center");
    return;
  }

  if (cmd == "laser") {
    if (estopActive) {
      laserOn = false;
      digitalWrite(PIN_LASER, LOW);
      sendError("estop aktif");
      return;
    }
    float nilai = 0.0f;
    if (!takeNumber(line, "on", nilai)) {
      sendError("nilai laser tidak valid");
      return;
    }
    laserOn = (nilai != 0.0f);
    digitalWrite(PIN_LASER, laserOn ? HIGH : LOW);
    lastCmdMs = millis();
    watchdogActive = false;
    sendAck("laser");
    return;
  }

  if (cmd == "pan_tilt") {
    if (estopActive) {
      sendError("estop aktif");
      return;
    }
    float pan = 0.0f;
    float tilt = 0.0f;
    if (!takeNumber(line, "pan", pan) || !takeNumber(line, "tilt", tilt)) {
      sendError("nilai pan/tilt tidak valid");
      return;
    }
    if (pan < PAN_MIN || pan > PAN_MAX || tilt < TILT_MIN || tilt > TILT_MAX) {
      sendError("sudut di luar batas aman");
      return;
    }
    panTarget = pan;
    tiltTarget = tilt;
    lastCmdMs = millis();
    watchdogActive = false;
    sendAck("pan_tilt");
    return;
  }

  sendError("perintah tidak dikenal");
}

// --------------------------- Setup & Loop -----------------------------------
void setup() {
  // Laser mulai dalam keadaan mati.
  pinMode(PIN_LASER, OUTPUT);
  laserOn = false;
  digitalWrite(PIN_LASER, LOW);

  Serial.begin(115200);
  lineBuf.reserve(MAX_LINE_LEN);

  servoPan.attach(PIN_SERVO_PAN);
  servoTilt.attach(PIN_SERVO_TILT);
  servoPan.write((int)PAN_CENTER);
  servoTilt.write((int)TILT_CENTER);
  panNow = PAN_CENTER;
  tiltNow = TILT_CENTER;

  unsigned long now = millis();
  lastCmdMs = now;
  lastStatusMs = now;
  lastStepMs = now;

  Serial.println(F("{\"event\":\"ready\",\"baud\":115200}"));
  sendStatus();
}

void loop() {
  // Baca perintah serial per baris
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length() > 0) {
        String line = lineBuf;
        lineBuf = "";
        processCommand(line);
      }
    } else if (lineBuf.length() < MAX_LINE_LEN) {
      lineBuf += c;
    } else {
      lineBuf = "";  // buang baris yang terlalu panjang
    }
  }

  unsigned long now = millis();

  // Watchdog: bila Jetson berhenti mengirim perintah, bekukan posisi
  if (!estopActive && (now - lastCmdMs > WATCHDOG_MS)) {
    if (!watchdogActive) {
      watchdogActive = true;
      freezeServo();
      laserOn = false;
      digitalWrite(PIN_LASER, LOW);
    }
  }

  // Gerak bertahap menuju target (mengurangi lonjakan arus servo)
  if (now - lastStepMs >= STEP_INTERVAL_MS) {
    lastStepMs = now;
    bool changed = false;

    float dPan = panTarget - panNow;
    if (fabs(dPan) > 0.01f) {
      if (dPan > STEP_DEG) dPan = STEP_DEG;
      if (dPan < -STEP_DEG) dPan = -STEP_DEG;
      panNow += dPan;
      changed = true;
    }

    float dTilt = tiltTarget - tiltNow;
    if (fabs(dTilt) > 0.01f) {
      if (dTilt > STEP_DEG) dTilt = STEP_DEG;
      if (dTilt < -STEP_DEG) dTilt = -STEP_DEG;
      tiltNow += dTilt;
      changed = true;
    }

    if (changed) {
      servoPan.write((int)lround(panNow));
      servoTilt.write((int)lround(tiltNow));
    }
  }

  // Jaga level pin laser sesuai status perintah terakhir
  digitalWrite(PIN_LASER, laserOn ? HIGH : LOW);

  // Kirim status berkala ke Jetson
  if (now - lastStatusMs >= STATUS_MS) {
    lastStatusMs = now;
    sendStatus();
  }
}
