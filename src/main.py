#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// =========================================================================
// 1. KONFIGURASI PIN, ARAH MOTOR & WI-FI AP
// =========================================================================
const int PIN_IN1 = 26;
const int PIN_IN2 = 27;
const int PIN_ENA = 25;

const int PIN_IN3 = 14;
const int PIN_IN4 = 32;
const int PIN_ENB = 33;

// [TUNE] Ubah ke -1 jika arah putaran motor terbalik saat maju
int dirM1 = 1;
int dirM2 = -1;

const uint8_t MPU_ADDR = 0x68;

const char* AP_SSID = "BalanceBot-Tune";
const char* AP_PASS = "12345678"; // Minimal 8 karakter

// =========================================================================
// 2. PARAMETER TUNING & KONTROL GERAK
// =========================================================================
float setpointDeg = 0.0f;

float kp = 18.0f;
float ki = 0.0f;
float kd = 0.8f;

int minPwmLeft  = 75;
int minPwmRight = 85;

float leftTrim  = 1.00f;
float rightTrim = 1.00f;

float integralLimit  = 100.0f;
float fallAngleLimit = 40.0f;
float angleDeadband  = 0.5f;
float filterAlpha    = 0.985f;

// [TUNE] Besaran kemiringan target saat maju/mundur (derajat) & offset belok (PWM)
float moveTiltDeg      = 2.5f;
float turnPwmOffset    = 28.0f;
const unsigned long MOVE_TIMEOUT_MS = 450;

const unsigned long LOOP_INTERVAL_US = 5000UL; // ~200 Hz

// =========================================================================
// 3. VARIABEL INTERNAL & WEB SERVER
// =========================================================================
WebServer server(80);
Preferences prefs;

float pitch = 0.0f;
float roll  = 0.0f;
float currentAngle = 0.0f;
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;

float integralErr = 0.0f;
float prevError   = 0.0f;
unsigned long lastMicros = 0;

// State kontrol gerakan dari web (-1, 0, +1)
int moveDir = 0;
int turnDir = 0;
unsigned long lastDriveCmdMs = 0;

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>Balance Robot Control & Calibration</title>
  <style>
    body { font-family: Arial, sans-serif; max-width: 520px; margin: 16px auto; padding: 0 14px; background: #121417; color: #f0f2f5; user-select: none; -webkit-user-select: none; }
    .card { background: #1c2026; border-radius: 10px; padding: 14px; margin-bottom: 12px; }
    .row { display: flex; justify-content: space-between; align-items: center; margin: 10px 0; gap: 10px; }
    input[type=number] { width: 105px; padding: 6px; border-radius: 6px; border: 1px solid #3a414c; background: #121417; color: #fff; }
    button { padding: 10px 14px; border: none; border-radius: 8px; cursor: pointer; font-weight: bold; }
    .btn-apply { background: #2b7de9; color: #fff; }
    .btn-save { background: #1f9d55; color: #fff; }
    .btn-zero { background: #b83227; color: #fff; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 10px; }
    .btn-drive { padding: 14px 8px; background: #2a303a; color: #fff; font-size: 0.95em; touch-action: none; }
    .btn-drive:active { background: #2b7de9; }
    .btn-stop { background: #8f2d24; color: #fff; }
    .status { font-size: 0.9em; color: #9aa5b4; margin-top: 8px; }
  </style>
</head>
<body>
  <h2>Robot Kontrol & Kalibrasi</h2>

  <div class="card">
    <div>Sudut Terbaca: <strong id="ang">0.00</strong>°</div>
    <div class="status" id="msg">Siap (192.168.4.1).</div>

    <div class="dpad">
      <div></div>
      <button class="btn-drive" onpointerdown="setDrive(1,0)" onpointerup="stopDrive()" onpointercancel="stopDrive()" onpointerleave="stopDrive()">Maju</button>
      <div></div>

      <button class="btn-drive" onpointerdown="setDrive(0,-1)" onpointerup="stopDrive()" onpointercancel="stopDrive()" onpointerleave="stopDrive()">Kiri</button>
      <button class="btn-drive btn-stop" onclick="stopDrive()">Stop</button>
      <button class="btn-drive" onpointerdown="setDrive(0,1)" onpointerup="stopDrive()" onpointercancel="stopDrive()" onpointerleave="stopDrive()">Kanan</button>

      <div></div>
      <button class="btn-drive" onpointerdown="setDrive(-1,0)" onpointerup="stopDrive()" onpointercancel="stopDrive()" onpointerleave="stopDrive()">Mundur</button>
      <div></div>
    </div>
  </div>

  <div class="card">
    <div class="row"><label>Setpoint (deg)</label><input id="sp" type="number" step="0.1"></div>
    <div class="row"><label>Kp</label><input id="kp" type="number" step="0.5"></div>
    <div class="row"><label>Ki</label><input id="ki" type="number" step="0.05"></div>
    <div class="row"><label>Kd</label><input id="kd" type="number" step="0.05"></div>
    <div class="row"><label>Min PWM Kiri</label><input id="ml" type="number" step="1"></div>
    <div class="row"><label>Min PWM Kanan</label><input id="mr" type="number" step="1"></div>
    <div class="row"><label>Trim Kiri</label><input id="tl" type="number" step="0.01"></div>
    <div class="row"><label>Trim Kanan</label><input id="tr" type="number" step="0.01"></div>

    <div class="row" style="margin-top:16px;">
      <button class="btn-apply" onclick="applyVals()">Terapkan</button>
      <button class="btn-save" onclick="saveVals()">Simpan Flash</button>
      <button class="btn-zero" onclick="resetInt()">Reset I</button>
    </div>
  </div>

<script>
let keepAliveTimer = null;
let curMove = 0, curTurn = 0;

async function sendDrive(m, t) {
  try {
    await fetch(`/drive?m=${m}&t=${t}`);
  } catch (e) {}
}

function setDrive(m, t) {
  curMove = m;
  curTurn = t;
  sendDrive(curMove, curTurn);
  clearInterval(keepAliveTimer);
  keepAliveTimer = setInterval(() => sendDrive(curMove, curTurn), 180);
}

function stopDrive() {
  curMove = 0;
  curTurn = 0;
  clearInterval(keepAliveTimer);
  keepAliveTimer = null;
  sendDrive(0, 0);
}

async function loadState() {
  const r = await fetch('/state');
  const d = await r.json();
  document.getElementById('sp').value = d.sp;
  document.getElementById('kp').value = d.kp;
  document.getElementById('ki').value = d.ki;
  document.getElementById('kd').value = d.kd;
  document.getElementById('ml').value = d.ml;
  document.getElementById('mr').value = d.mr;
  document.getElementById('tl').value = d.tl;
  document.getElementById('tr').value = d.tr;
}

async function applyVals() {
  const q = new URLSearchParams({
    sp: document.getElementById('sp').value,
    kp: document.getElementById('kp').value,
    ki: document.getElementById('ki').value,
    kd: document.getElementById('kd').value,
    ml: document.getElementById('ml').value,
    mr: document.getElementById('mr').value,
    tl: document.getElementById('tl').value,
    tr: document.getElementById('tr').value
  });
  const r = await fetch('/set?' + q.toString());
  document.getElementById('msg').innerText = await r.text();
}

async function saveVals() {
  await applyVals();
  const r = await fetch('/save');
  document.getElementById('msg').innerText = await r.text();
}

async function resetInt() {
  const r = await fetch('/reseti');
  document.getElementById('msg').innerText = await r.text();
}

setInterval(async () => {
  try {
    const r = await fetch('/angle');
    document.getElementById('ang').innerText = await r.text();
  } catch (e) {}
}, 250);

loadState();
</script>
</body>
</html>
)rawliteral";

void loadCalibrationNvs() {
  prefs.begin("robot_cal", true);
  setpointDeg = prefs.getFloat("sp", setpointDeg);
  kp          = prefs.getFloat("kp", kp);
  ki          = prefs.getFloat("ki", ki);
  kd          = prefs.getFloat("kd", kd);
  minPwmLeft  = prefs.getInt("ml", minPwmLeft);
  minPwmRight = prefs.getInt("mr", minPwmRight);
  leftTrim    = prefs.getFloat("tl", leftTrim);
  rightTrim   = prefs.getFloat("tr", rightTrim);
  prefs.end();
}

void saveCalibrationNvs() {
  prefs.begin("robot_cal", false);
  prefs.putFloat("sp", setpointDeg);
  prefs.putFloat("kp", kp);
  prefs.putFloat("ki", ki);
  prefs.putFloat("kd", kd);
  prefs.putInt("ml", minPwmLeft);
  prefs.putInt("mr", minPwmRight);
  prefs.putFloat("tl", leftTrim);
  prefs.putFloat("tr", rightTrim);
  prefs.end();
}

void setupWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/drive", []() {
    if (server.hasArg("m")) moveDir = constrain(server.arg("m").toInt(), -1, 1);
    if (server.hasArg("t")) turnDir = constrain(server.arg("t").toInt(), -1, 1);
    lastDriveCmdMs = millis();
    server.send(200, "text/plain", "OK");
  });

  server.on("/state", []() {
    String json = "{";
    json += "\"sp\":" + String(setpointDeg, 2) + ",";
    json += "\"kp\":" + String(kp, 3) + ",";
    json += "\"ki\":" + String(ki, 3) + ",";
    json += "\"kd\":" + String(kd, 3) + ",";
    json += "\"ml\":" + String(minPwmLeft) + ",";
    json += "\"mr\":" + String(minPwmRight) + ",";
    json += "\"tl\":" + String(leftTrim, 2) + ",";
    json += "\"tr\":" + String(rightTrim, 2);
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/set", []() {
    if (server.hasArg("sp")) setpointDeg = server.arg("sp").toFloat();
    if (server.hasArg("kp")) kp          = server.arg("kp").toFloat();
    if (server.hasArg("ki")) { ki = server.arg("ki").toFloat(); integralErr = 0.0f; }
    if (server.hasArg("kd")) kd          = server.arg("kd").toFloat();
    if (server.hasArg("ml")) minPwmLeft  = constrain(server.arg("ml").toInt(), 0, 255);
    if (server.hasArg("mr")) minPwmRight = constrain(server.arg("mr").toInt(), 0, 255);
    if (server.hasArg("tl")) leftTrim    = constrain(server.arg("tl").toFloat(), 0.5f, 1.5f);
    if (server.hasArg("tr")) rightTrim   = constrain(server.arg("tr").toFloat(), 0.5f, 1.5f);
    server.send(200, "text/plain", "Parameter diterapkan ke RAM.");
  });

  server.on("/save", []() {
    saveCalibrationNvs();
    server.send(200, "text/plain", "Tersimpan permanen di Flash (NVS).");
  });

  server.on("/reseti", []() {
    integralErr = 0.0f;
    prevError   = 0.0f;
    server.send(200, "text/plain", "Integral di-reset.");
  });

  server.on("/angle", []() {
    server.send(200, "text/plain", String(currentAngle, 2));
  });

  server.begin();
}

void setSingleMotor(int pinInA, int pinInB, int pinEn, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(pinInA, HIGH);
    digitalWrite(pinInB, LOW);
  } else if (speed < 0) {
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, HIGH);
  } else {
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, LOW);
  }
  analogWrite(pinEn, abs(speed));
}

void setMotors(int speedM1, int speedM2) {
  setSingleMotor(PIN_IN1, PIN_IN2, PIN_ENA, speedM1 * dirM1);
  setSingleMotor(PIN_IN3, PIN_IN4, PIN_ENB, speedM2 * dirM2);
}

int compensateMotorPwm(float rawCmd, int minPwm, float trimScale) {
  float scaled = rawCmd * trimScale;
  if (abs(scaled) < 0.5f) return 0;
  int sign = (scaled > 0.0f) ? 1 : -1;
  int mag  = (int)round(abs(scaled));
  if (mag < minPwm) mag = minPwm;
  return sign * constrain(mag, 0, 255);
}

bool readMpuRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

void calibrateGyro() {
  long sumGx = 0, sumGy = 0;
  int valid = 0;
  for (int i = 0; i < 400; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readMpuRaw(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
      sumGy += gy;
      valid++;
    }
    delay(2);
  }
  if (valid > 0) {
    gyroBiasX = (float)sumGx / valid;
    gyroBiasY = (float)sumGy / valid;
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  setMotors(0, 0);

  loadCalibrationNvs();
  setupWebServer();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  delay(100);
  calibrateGyro();

  int16_t ax, ay, az, gx, gy, gz;
  if (readMpuRaw(ax, ay, az, gx, gy, gz)) {
    float fax = ax / 16384.0f;
    float fay = ay / 16384.0f;
    float faz = az / 16384.0f;
    pitch = atan2(fax, sqrt(fay * fay + faz * faz)) * 180.0f / PI;
    roll  = atan2(fay, sqrt(fax * fax + faz * faz)) * 180.0f / PI;
  }
  currentAngle = pitch;

  lastMicros = micros();
}

void loop() {
  server.handleClient();

  if ((moveDir != 0 || turnDir != 0) && (millis() - lastDriveCmdMs > MOVE_TIMEOUT_MS)) {
    moveDir = 0;
    turnDir = 0;
  }

  unsigned long nowUs = micros();
  unsigned long elapsedUs = nowUs - lastMicros;
  if (elapsedUs < LOOP_INTERVAL_US) return;

  float dt = elapsedUs / 1000000.0f;
  if (dt > 0.05f) dt = LOOP_INTERVAL_US / 1000000.0f;
  lastMicros = nowUs;

  int16_t ax, ay, az, gx, gy, gz;
  if (!readMpuRaw(ax, ay, az, gx, gy, gz)) return;

  float fax = ax / 16384.0f;
  float fay = ay / 16384.0f;
  float faz = az / 16384.0f;

  float accelPitch = atan2(fax, sqrt(fay * fay + faz * faz)) * 180.0f / PI;
  float accelRoll  = atan2(fay, sqrt(fax * fax + faz * faz)) * 180.0f / PI;

  float gyroRateX = (gx - gyroBiasX) / 131.0f;
  float gyroRateY = (gy - gyroBiasY) / 131.0f;

  pitch = filterAlpha * (pitch + gyroRateY * dt) + (1.0f - filterAlpha) * accelPitch;
  roll  = filterAlpha * (roll  + gyroRateX * dt) + (1.0f - filterAlpha) * accelRoll;

  // [TUNE] Ubah ke 'roll' jika sumbu depan-belakang chassis terbaca di roll
  currentAngle = pitch;

  if (abs(currentAngle - setpointDeg - (moveDir * moveTiltDeg)) > fallAngleLimit) {
    integralErr = 0.0f;
    prevError   = 0.0f;
    setMotors(0, 0);
    return;
  }

  float targetAngle = setpointDeg + (moveDir * moveTiltDeg);
  float error = currentAngle - targetAngle;
  if (abs(error) < angleDeadband) {
    error = 0.0f;
  }

  integralErr = constrain(integralErr + error * dt, -integralLimit, integralLimit);
  float derivative = (error - prevError) / dt;
  prevError = error;

  float pidOut = (kp * error) + (ki * integralErr) + (kd * derivative);

  float moveCmd = 0.0f;
  float turnCmd = turnDir * turnPwmOffset;

  int pwmLeft  = compensateMotorPwm(pidOut + moveCmd + turnCmd, minPwmLeft, leftTrim);
  int pwmRight = compensateMotorPwm(pidOut + moveCmd - turnCmd, minPwmRight, rightTrim);

  setMotors(pwmLeft, pwmRight);
}
