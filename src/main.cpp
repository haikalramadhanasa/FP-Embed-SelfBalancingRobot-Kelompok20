/*
 * SELF BALANCING ROBOT — BBT8 WiFi WEB TUNING & CONTROL (KHUSUS HARDWARE ANDA)
 *   MCU         : ESP32 NodeMCU-32S (Arduino / PlatformIO, FreeRTOS 200 Hz Core 1)
 *   IMU         : MPU6050 (WHO_AM_I=0x68), SDA=21, SCL=22, USE_AXIS_X=true
 *   Driver L298N: ENA=25, IN1=26, IN2=27 (Kiri,  MOTOR_L_DIR=-1)
 *                 ENB=33, IN3=32, IN4=14 (Kanan, MOTOR_R_DIR=+1)
 *   Mode PWM    : Bisa diganti LIVE di Web UI (Tab "Profil NVS & Arah HW"):
 *                 - Virtual-Jumper (IN-PWM, default — terbukti berdiri 15 detik!)
 *                 - Mode B Standar (ENA/ENB Fast-Decay PWM)
 *   WiFi AP     : SSID "BalanceBot" | Password "12345678" | http://192.168.4.1
 *   Routes      : GET /, GET /status, POST /command, GET /api/{state,data,set,cmd,drive,manual,hw,save,load,del}
 *   USB Serial  : 115200 baud CLI tetap aktif (p i d n nd j s z zl zr y a t e o m ml mr f c l r)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_system.h>
#include <stdarg.h>
#include <math.h>
#include "web_ui.h"

WebServer server(80);
Preferences prefs;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

const char *AP_SSID = "BalanceBoti";
const char *AP_PASS = "12345678";

// ================== PIN TERVERIFIKASI DI ROBOT ANDA ==================
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;

constexpr int ENA = 25;   // Enable motor kiri
constexpr int IN1 = 26;   // Motor kiri
constexpr int IN2 = 27;
constexpr int ENB = 33;   // Enable motor kanan
constexpr int IN3 = 32;   // Motor kanan
constexpr int IN4 = 14;

// ================== KONSTANTA PWM & IMU ==================
constexpr int      PWM_FREQ     = 1000;
constexpr int      PWM_RES      = 8;
constexpr int      PWM_MAX      = 255;
constexpr int      CH_IN1 = 0, CH_IN2 = 1, CH_IN3 = 2, CH_IN4 = 3;
constexpr int      CH_ENA = 4, CH_ENB = 5;

constexpr float    ACCEL_SCALE  = 16384.0f;
constexpr float    GYRO_SCALE   = 65.5f;
constexpr float    ALPHA        = 0.995f;
constexpr uint32_t CTRL_MS      = 5;       // 200 Hz

// ================== MODEL MOTOR & PENGAMAN ==================
constexpr float MOTOR_K1        = 0.013083f;
constexpr float MOTOR_K2        = 0.003738f;
constexpr float MOTOR_TC        = 0.01872f;
constexpr float INERTIA_A_VJ    = 0.0013156f; // inersia efektif CAD 3-tingkat (Mode A Virtual-Jumper)
constexpr float INERTIA_A_EN    = 0.001416f;  // Mode B ENA/ENB
constexpr float V_NET_NOM       = 4.8f;
constexpr float VHAT_MAX        = 15.0f;
constexpr int   PWM_SLEW_STEP   = 50;         // maks perubahan PWM per 5 ms (~25 ms 0->255, anti brownout)

constexpr float FALL_ANGLE      = 16.0f;
constexpr float RESTART_ANGLE   = 3.5f;
constexpr float LEAN_START_SLEW = 6.0f;
constexpr float LEAN_STOP_SLEW  = 2.5f;     // deg/s on return to neutral
constexpr float DRIVE_STOP_FADE = 0.45f;    // seconds to blend drive gain back to stand gain
constexpr float STOP_BRAKE_TIME = 1.25f;
constexpr float STOP_TRIM_HOLD = 1.5f;       // seconds after releasing forward/reverse
constexpr float STOP_BRAKE_TAPER = 0.20f;
constexpr float STOP_SPEED_FILTER = 0.08f;
constexpr float STOP_SPEED_DEADBAND = 0.55f;
constexpr float STOP_LEAN_PER_SPEED = 0.30f;
constexpr float STOP_LEAN_LIMIT = 0.50f;
constexpr float STOP_BRAKE_FULL_RATE = 25.0f;  // deg/s
constexpr float STOP_BRAKE_CUTOFF_RATE = 80.0f;
constexpr float STOP_BRAKE_RESTORE_SLEW = 3.0f; // deg/s of recovery toward the brake demand
constexpr float TURN_SLEW       = 350.0f;
constexpr float TRIM_MAX        = 1.0f;
constexpr float VTERM_STAND_MAX = 95.0f;
constexpr float VTERM_DRIVE_MAX = 185.0f;

// ================== PARAMETER TUNABLE (NVS 'BBTB') ==================
constexpr uint32_t PARAMS_MAGIC = 0x42425442; // 'BBTB'

struct Params {
  uint32_t magic    = PARAMS_MAGIC;
  float Kp          = 70.0f;
  float Ki          = 6.0f;
  float Kd          = 1.85f;
  float iLimit      = 1.0f;
  float Kv          = 4.5f;
  float kvDrive     = 30.0f;
  float kt          = -0.05f;
  float setpoint    = 0.05f;
  float maxLean     = 1.00f;
  float maxTurn     = 75.0f;
  int   dzL         = 75;
  int   dzR         = 82;
  float yawKp       = 0.0f;
  int   speedPct    = 80;
  int   remoteMs    = 500;
  // Hardware direction & mode flags (editable live in Web UI)
  int8_t motorLDir  = -1;   // terverifikasi di robot Anda
  int8_t motorRDir  =  1;   // terverifikasi di robot Anda
  int8_t fwdSign    =  1;
  int8_t turnSign   =  1;
  int8_t angleSign  =  1;
  int8_t pwmModeVJ  =  1;   // 1 = Virtual-Jumper IN-PWM (aktif & terbukti 15s), 0 = ENA/ENB Fast-Decay
  int8_t imuAxis    =  0;   // 0 = Sumbu X (ay,az,gx), 1 = Sumbu Y (-ax,ay/az,gy)
};

struct SlotRec {
  uint32_t magic;
  char name[16];
  Params p;
};

constexpr int NUM_SLOTS = 6;
Params P;
int activeSlot = -1;

// ================== STATUS ANTAR-TASK ==================
volatile float    driveFwdF     = 0.0f;  // -1..+1
volatile float    driveTurnF    = 0.0f;  // -1..+1
volatile uint32_t lastDriveMs   = 0;
volatile bool     motorsEnabled = false;  // Require an explicit ARM after boot.

volatile bool     manualMode    = false;
volatile int      manualL       = 0;
volatile int      manualR       = 0;

volatile bool     reqResetInt   = false;
volatile bool     reqResetTrim  = false;
volatile bool     reqZero       = false;
volatile bool     reqCalib      = false;
volatile bool     reqMotorTest  = false;
volatile bool     reqSingleTest = false;
volatile uint8_t  singleMask    = 0;
volatile int      singlePwm     = 0;
volatile bool     reqApplyHw    = false;
volatile bool     biasDirty     = false;

volatile float    gyroOffset    = 0.0f;
volatile float    gzOffset      = 0.0f;

// Ring buffer 50 Hz untuk Web UI (64 sampel = 1.28 detik)
struct HistSample {
  uint32_t ms;
  float ang, tgt, rate, vhat, p, i, d, v, trim;
  int16_t pwmL, pwmR;
  int8_t st; // 0=DISARM/TUNGGU, 1=AKTIF, 2=JATUH, 4=MANUAL
};

constexpr int HIST_CAP = 64;
HistSample histBuf[HIST_CAP];
volatile uint32_t histSeq = 0;

struct TelSnap {
  uint32_t ms;
  float ang, tgt, rate, out;
  float pTerm, iTerm, dTerm, vTerm;
  float vhat, trim, lean;
  int   pwmL, pwmR;
  uint32_t dtMaxUs;
  int8_t st; // 0=TUNGGU, 1=AKTIF, 2=JATUH, 4=MANUAL, -1=OFF
  float rawAx, rawAy, rawAz, rawGx, rawGy, rawGz, accAng;
};

TelSnap gTel = {};
volatile uint32_t gDtMaxUs = 0;

bool     serialLog  = false;
bool     rawLog     = false;
uint32_t lastPrint  = 0;
String   serialBuf  = "";
uint8_t  mpuAddr    = 0x68;
uint8_t  gWhoAmI    = 0x00;

// ================== I2C MPU6050 ==================
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(mpuAddr, (uint8_t)1) != 1) return 0xFF;
  return Wire.available() ? Wire.read() : 0xFF;
}

bool readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)14) != 14) return false;
  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read();
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

bool setupMPU() {
  mpuAddr = 0x68;
  writeReg(0x6B, 0x80); delay(100);
  writeReg(0x6B, 0x01); delay(50);
  writeReg(0x19, 0x00);
  writeReg(0x1A, 0x03); // gyro DLPF ~41 Hz
  writeReg(0x1B, 0x08); // +-500 dps
  writeReg(0x1C, 0x00); // +-2g
  writeReg(0x1D, 0x03);
  delay(50);

  uint8_t who = readReg(0x75);
  if (who == 0x00 || who == 0xFF) {
    mpuAddr = 0x69;
    writeReg(0x6B, 0x80); delay(100);
    writeReg(0x6B, 0x01); delay(50);
    writeReg(0x19, 0x00); writeReg(0x1A, 0x03);
    writeReg(0x1B, 0x08); writeReg(0x1C, 0x00); writeReg(0x1D, 0x03);
    delay(50);
    who = readReg(0x75);
    if (who == 0x00 || who == 0xFF) mpuAddr = 0x68;
  }
  gWhoAmI = who;
  Serial.printf("MPU addr=0x%02X WHO_AM_I=0x%02X\n", mpuAddr, who);
  return (who != 0x00 && who != 0xFF);
}

bool readScaledIMU(int8_t angleSign, int8_t imuAxis, float &ax, float &ay, float &az,
                   float &gx, float &gy, float &gz,
                   float &accAngle, float &pitchRate) {
  int16_t rax, ray, raz, rgx, rgy, rgz;
  if (!readMPU(rax, ray, raz, rgx, rgy, rgz)) return false;
  ax = rax / ACCEL_SCALE; ay = ray / ACCEL_SCALE; az = raz / ACCEL_SCALE;
  gx = rgx / GYRO_SCALE;  gy = rgy / GYRO_SCALE;  gz = rgz / GYRO_SCALE;
  float s = (angleSign >= 0) ? 1.0f : -1.0f;
  if (imuAxis == 0) {
    accAngle  = atan2f(ay, az) * RAD_TO_DEG * s;
    pitchRate = gx * s;
  } else {
    accAngle  = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG * s;
    pitchRate = gy * s;
  }
  return true;
}

bool calibrateGyro(int8_t angleSign, int8_t imuAxis, bool force = false) {
  Serial.println("Kalibrasi gyro... JANGAN GERAKKAN ROBOT");
  const int N = 400;
  float sumP = 0.0f, sumZ = 0.0f;
  float mn = 1000.0f, mx = -1000.0f;
  int ok = 0;
  float ax, ay, az, gx, gy, gz, accA, rate;
  for (int i = 0; i < N; i++) {
    if (readScaledIMU(angleSign, imuAxis, ax, ay, az, gx, gy, gz, accA, rate)) {
      sumP += rate; sumZ += gz;
      if (rate < mn) mn = rate;
      if (rate > mx) mx = rate;
      ok++;
    }
    delay(2);
  }
  if (ok == 0) return false;
  float span = mx - mn;
  if (!force && span > 8.0f && prefs.isKey("gbias")) {
    Serial.printf("PERINGATAN: robot bergerak saat boot (span=%.1f dps) -> pakai gBias NVS lama=%.3f\n",
                  span, gyroOffset);
    return false;
  }
  gyroOffset = sumP / ok;
  gzOffset   = sumZ / ok;
  biasDirty  = true;
  Serial.printf("Gyro offset pitch=%.3f yaw=%.3f dps (span=%.2f)\n", gyroOffset, gzOffset, span);
  return true;
}

// ================== MOTOR DRIVER DUAL-MODE (VIRTUAL-JUMPER / ENA-ENB) ==================
bool curPwmModeVJ = true;

inline void pwmOut(int pin, int ch, int val) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch; ledcWrite(pin, val);
#else
  (void)pin; ledcWrite(ch, val);
#endif
}

inline void attachPwmPin(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch; ledcAttach(pin, PWM_FREQ, PWM_RES);
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
#endif
  pwmOut(pin, ch, 0);
}

inline void detachPwmPin(int pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcDetach(pin);
#else
  ledcDetachPin(pin);
#endif
}

void configureMotorPins(bool vjMode) {
  curPwmModeVJ = vjMode;
  detachPwmPin(IN1); detachPwmPin(IN2); detachPwmPin(IN3); detachPwmPin(IN4);
  detachPwmPin(ENA); detachPwmPin(ENB);
  if (vjMode) {
    pinMode(ENA, OUTPUT); digitalWrite(ENA, LOW);
    pinMode(ENB, OUTPUT); digitalWrite(ENB, LOW);
    attachPwmPin(IN1, CH_IN1); attachPwmPin(IN2, CH_IN2);
    attachPwmPin(IN3, CH_IN3); attachPwmPin(IN4, CH_IN4);
  } else {
    pinMode(IN1, OUTPUT); digitalWrite(IN1, LOW);
    pinMode(IN2, OUTPUT); digitalWrite(IN2, LOW);
    pinMode(IN3, OUTPUT); digitalWrite(IN3, LOW);
    pinMode(IN4, OUTPUT); digitalWrite(IN4, LOW);
    attachPwmPin(ENA, CH_ENA); attachPwmPin(ENB, CH_ENB);
  }
}

void motorsOff() {
  if (curPwmModeVJ) {
    digitalWrite(ENA, LOW); digitalWrite(ENB, LOW);
    pwmOut(IN1, CH_IN1, 0); pwmOut(IN2, CH_IN2, 0);
    pwmOut(IN3, CH_IN3, 0); pwmOut(IN4, CH_IN4, 0);
  } else {
    pwmOut(ENA, CH_ENA, 0); pwmOut(ENB, CH_ENB, 0);
    digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  }
}

void driveMotorRawSide(bool isLeft, int rawPwm, int dir) {
  int mag = constrain(abs(rawPwm), 0, PWM_MAX);
  int hwVal = rawPwm * dir;
  int pA = isLeft ? IN1 : IN3;
  int pB = isLeft ? IN2 : IN4;
  int cA = isLeft ? CH_IN1 : CH_IN3;
  int cB = isLeft ? CH_IN2 : CH_IN4;
  int pE = isLeft ? ENA : ENB;
  int cE = isLeft ? CH_ENA : CH_ENB;

  if (curPwmModeVJ) {
    if (hwVal > 0 && mag > 0)      { digitalWrite(pE, HIGH); pwmOut(pA, cA, mag); pwmOut(pB, cB, 0); }
    else if (hwVal < 0 && mag > 0) { digitalWrite(pE, HIGH); pwmOut(pA, cA, 0);   pwmOut(pB, cB, mag); }
    else                           { pwmOut(pA, cA, 0); pwmOut(pB, cB, 0); digitalWrite(pE, LOW); }
  } else {
    if (hwVal > 0 && mag > 0)      { digitalWrite(pB, LOW); digitalWrite(pA, HIGH); pwmOut(pE, cE, mag); }
    else if (hwVal < 0 && mag > 0) { digitalWrite(pA, LOW); digitalWrite(pB, HIGH); pwmOut(pE, cE, mag); }
    else                           { digitalWrite(pA, LOW); digitalWrite(pB, LOW);  pwmOut(pE, cE, 0); }
  }
}

int calcMotorDzPwm(float cmd, int dz) {
  if (fabsf(cmd) < 1.0f) return 0;
  float a = constrain(fabsf(cmd), 0.0f, (float)PWM_MAX);
  int dzC = constrain(dz, 0, 200);
  int mag = constrain((int)(dzC + a * (PWM_MAX - dzC) / (float)PWM_MAX + 0.5f), 0, PWM_MAX);
  return (cmd > 0.0f) ? mag : -mag;
}

int driveMotorDzSide(bool isLeft, float cmd, int dz, int dir) {
  int signedRobot = calcMotorDzPwm(cmd, dz);
  driveMotorRawSide(isLeft, signedRobot, dir);
  return signedRobot;
}

inline int slewPwm(int prev, int tgt) {
  if (abs(tgt) <= 150) return tgt; // balik arah +-75..+-150 instan (0 ms delay!)
  return constrain(tgt, prev - PWM_SLEW_STEP, prev + PWM_SLEW_STEP);
}

void runBothMotorTest(const Params &c) {
  motorsOff();
  driveMotorDzSide(true, 130, c.dzL, c.motorLDir);
  delay(1000); motorsOff(); delay(200);
  driveMotorDzSide(false, 130, c.dzR, c.motorRDir);
  delay(1000); motorsOff(); delay(200);
  driveMotorDzSide(true, -130, c.dzL, c.motorLDir);
  driveMotorDzSide(false, -130, c.dzR, c.motorRDir);
  delay(1000); motorsOff();
}

void runSingleRawTest(uint8_t mask, int pwm, const Params &c) {
  motorsOff();
  pwm = constrain(pwm, -255, 255);
  if (mask & 1) driveMotorRawSide(true, pwm, c.motorLDir);
  if (mask & 2) driveMotorRawSide(false, pwm, c.motorRDir);
  delay(1000); motorsOff(); delay(200);
  if (mask & 1) driveMotorRawSide(true, -pwm, c.motorLDir);
  if (mask & 2) driveMotorRawSide(false, -pwm, c.motorRDir);
  delay(1000); motorsOff();
}

// ================== CONTROL TASK 200 Hz (Core 1, Priority 5) ==================
void controlTask(void *) {
  float angle = 0.0f, integral = 0.0f, output = 0.0f;
  float vhat = 0.0f, trim = 0.0f, leanCur = 0.0f, turnCur = 0.0f, lastDuty = 0.0f;
  float kvCur = P.Kv;
  float driveBlend = 0.0f;
  float brakeTimeLeft = 0.0f, stopSpeed = 0.0f;
  float stopTrimLeft = 0.0f;
  float stopBrakeLean = 0.0f;
  bool first = true;
  bool fallen = true;
  uint8_t i2cFail = 0;
  uint16_t satCnt = 0;
  uint8_t histDiv = 0;
  int prevPwmL = 0, prevPwmR = 0;

  const TickType_t period = (pdMS_TO_TICKS(CTRL_MS) > 0) ? pdMS_TO_TICKS(CTRL_MS) : 1;
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros();

  for (;;) {
    vTaskDelayUntil(&wake, period);

    Params c;
    float fwd, trn;
    uint32_t lastDrv;
    bool motEn, manOn;
    int manL, manR;

    portENTER_CRITICAL(&mux);
    c       = P;
    fwd     = driveFwdF;
    trn     = driveTurnF;
    lastDrv = lastDriveMs;
    motEn   = motorsEnabled;
    manOn   = manualMode;
    manL    = manualL;
    manR    = manualR;
    portEXIT_CRITICAL(&mux);

    if (reqApplyHw) {
      reqApplyHw = false;
      motorsOff();
      configureMotorPins(c.pwmModeVJ != 0);
    }
    if (!motEn || manOn) {
      driveBlend = 0.0f;
      brakeTimeLeft = 0.0f;
      stopSpeed = 0.0f;
      stopTrimLeft = 0.0f;
      stopBrakeLean = 0.0f;
    }
    if (reqResetInt)  { reqResetInt = false; integral = 0.0f; }
    if (reqResetTrim) { reqResetTrim = false; trim = 0.0f; }

    if (reqCalib || reqMotorTest || reqSingleTest) {
      motorsOff();
      fallen = true;
      prevPwmL = 0; prevPwmR = 0;
      integral = 0.0f; vhat = 0.0f; trim = 0.0f; leanCur = 0.0f; turnCur = 0.0f;
      kvCur = c.Kv; lastDuty = 0.0f; output = 0.0f;
      driveBlend = 0.0f;
      brakeTimeLeft = 0.0f;
      stopSpeed = 0.0f;
      stopTrimLeft = 0.0f;
      stopBrakeLean = 0.0f;

      if (reqCalib)      { reqCalib = false; calibrateGyro(c.angleSign, c.imuAxis, true); first = true; }
      if (reqMotorTest)  { reqMotorTest = false; runBothMotorTest(c); }
      if (reqSingleTest) {
        uint8_t m = singleMask; int pw = singlePwm; reqSingleTest = false;
        runSingleRawTest(m, pw, c);
      }
      wake = xTaskGetTickCount();
      lastUs = micros();
      continue;
    }

    uint32_t nowUs = micros();
    uint32_t elapsedUs = nowUs - lastUs;
    lastUs = nowUs;
    if (elapsedUs > gDtMaxUs) gDtMaxUs = elapsedUs;
    float dt = constrain(elapsedUs * 1e-6f, 0.001f, 0.02f);

    float ax, ay, az, gx, gy, gz, accAngle, rawPitchRate;
    if (!readScaledIMU(c.angleSign, c.imuAxis, ax, ay, az, gx, gy, gz, accAngle, rawPitchRate)) {
      if (++i2cFail > 5) {
        motorsOff();
        fallen = true;
        integral = 0.0f; vhat = 0.0f; lastDuty = 0.0f; output = 0.0f;
        driveBlend = 0.0f;
        brakeTimeLeft = 0.0f;
        stopSpeed = 0.0f;
        stopTrimLeft = 0.0f;
        stopBrakeLean = 0.0f;
      }
      continue;
    }
    i2cFail = 0;

    float gyroRate = rawPitchRate - gyroOffset;
    float yawRate  = gz - gzOffset;
    if (first) { angle = accAngle; first = false; }
    else       { angle = ALPHA * (angle + gyroRate * dt) + (1.0f - ALPHA) * accAngle; }

    if (reqZero) {
      reqZero = false;
      portENTER_CRITICAL(&mux);
      P.setpoint = constrain(angle, -15.0f, 15.0f);
      c.setpoint = P.setpoint;
      portEXIT_CRITICAL(&mux);
      trim = 0.0f; integral = 0.0f;
    }

    uint32_t nowMs = millis();
    if ((fwd != 0.0f || trn != 0.0f) && (nowMs - lastDrv > (uint32_t)c.remoteMs)) {
      fwd = 0.0f; trn = 0.0f;
      portENTER_CRITICAL(&mux);
      driveFwdF = 0.0f; driveTurnF = 0.0f;
      portEXIT_CRITICAL(&mux);
    }

    float pTerm = 0.0f, iTerm = 0.0f, dTerm = 0.0f, vTerm = 0.0f;
    float targetAngle = c.setpoint;
    int pwmL = 0, pwmR = 0;
    int8_t stCode = 0;

    if (manOn) {
      fallen = true; satCnt = 0;
      output = 0.0f; integral = 0.0f; vhat = 0.0f; lastDuty = 0.0f;
      pwmL = constrain(manL, -255, 255);
      pwmR = constrain(manR, -255, 255);
      driveMotorRawSide(true, pwmL, c.motorLDir);
      driveMotorRawSide(false, pwmR, c.motorRDir);
      stCode = 4;
    } else {
      float balErr = angle - c.setpoint;
      if (!motEn) {
        fallen = true; satCnt = 0; stCode = -1;
      } else if (fabsf(balErr) > FALL_ANGLE || satCnt > 160) {
        fallen = true; satCnt = 0; stCode = 2;
      } else if (fallen && fabsf(balErr) < RESTART_ANGLE && fabsf(gyroRate) < 25.0f) {
        fallen = false; satCnt = 0;
        integral = 0.0f; vhat = 0.0f; trim = 0.0f; leanCur = 0.0f; turnCur = 0.0f;
        kvCur = c.Kv; lastDuty = 0.0f; output = 0.0f;
      }

      if (!fallen && motEn) {
        stCode = 1;
        float inertiaA = (c.pwmModeVJ != 0) ? INERTIA_A_VJ : INERTIA_A_EN;
        float Vh = (lastDuty != 0.0f) ? (lastDuty * V_NET_NOM) : 0.0f;
        float wr = vhat - gyroRate * 0.0174533f;
        float Th = 0.0f;
        if (!(fabsf(wr) < 0.05f && fabsf(MOTOR_K1 * Vh) <= MOTOR_TC)) {
          Th = 2.0f * (MOTOR_K1 * Vh - MOTOR_K2 * wr) - 2.0f * MOTOR_TC * tanhf(wr / 0.3f);
        }
        vhat = constrain(vhat + (Th / inertiaA) * dt, -VHAT_MAX, VHAT_MAX);

        float fwdEff = fwd * (float)c.fwdSign;
        const bool forwardRequested = fabsf(fwdEff) > 0.05f;
        const float leanTarget = forwardRequested ? fwdEff * c.maxLean * (float)c.speedPct / 100.0f : 0.0f;
        const bool returningToNeutral = !forwardRequested && (driveBlend > 0.0f || fabsf(leanCur) > 0.0f);
        const float leanSlew = (forwardRequested || !returningToNeutral)
                                 ? LEAN_START_SLEW : LEAN_STOP_SLEW;
        const float step = leanSlew * dt;
        leanCur += constrain(leanTarget - leanCur, -step, step);

        // Keep drive damping and trim freeze during release, then blend into standing.
        if (forwardRequested) driveBlend = 1.0f;
        else driveBlend = fmaxf(0.0f, driveBlend - dt / DRIVE_STOP_FADE);
        float brakeLean = 0.0f;
        if (forwardRequested || brakeTimeLeft > 0.0f) {
          stopSpeed += (vhat - stopSpeed) * (dt / (STOP_SPEED_FILTER + dt));
          if (forwardRequested) {
            brakeTimeLeft = STOP_BRAKE_TIME;
          } else {
            brakeTimeLeft = fmaxf(0.0f, brakeTimeLeft - dt);
            const float speedOutsideDeadband = fmaxf(0.0f, fabsf(stopSpeed) - STOP_SPEED_DEADBAND);
            const float brakeLimit = fminf(STOP_LEAN_LIMIT, c.maxLean * c.speedPct / 100.0f);
            const float taper = fminf(1.0f, brakeTimeLeft / STOP_BRAKE_TAPER);
            const float upright = constrain(1.0f - fabsf(balErr) / 4.0f, 0.0f, 1.0f);
            // A lean with the sign of vhat subtracts PWM of that sign through the pitch loop.
            brakeLean = copysignf(fminf(brakeLimit, STOP_LEAN_PER_SPEED * speedOutsideDeadband),
                                  stopSpeed) * taper * upright;
          }
        } else {
          stopSpeed = 0.0f;
        }
        // Give pitch recovery priority if the body starts rotating quickly.
        const float pitchRateScale = constrain((STOP_BRAKE_CUTOFF_RATE - fabsf(gyroRate))
                                     / (STOP_BRAKE_CUTOFF_RATE - STOP_BRAKE_FULL_RATE),
                                     0.0f, 1.0f);
        const float brakeTarget = brakeLean * pitchRateScale;
        const float restoreStep = STOP_BRAKE_RESTORE_SLEW * dt;
        if (brakeTarget * stopBrakeLean < 0.0f) {
          stopBrakeLean = 0.0f;
        } else if (fabsf(brakeTarget) < fabsf(stopBrakeLean)) {
          stopBrakeLean = brakeTarget;
        } else {
          stopBrakeLean += constrain(brakeTarget - stopBrakeLean, -restoreStep, restoreStep);
        }
        const bool movingOrStopping = forwardRequested || driveBlend > 0.0f
                                     || fabsf(leanCur) > 0.0f || brakeTimeLeft > 0.0f;
        const float kvTarget = c.Kv + driveBlend * (fmaxf(c.Kv, c.kvDrive) - c.Kv);
        kvCur += (kvTarget - kvCur) * 0.05f;

        if (forwardRequested) stopTrimLeft = STOP_TRIM_HOLD;
        else stopTrimLeft = fmaxf(0.0f, stopTrimLeft - dt);
        const bool standing = !movingOrStopping && stopTrimLeft == 0.0f && fabsf(trn) < 0.05f;
        if (standing && fabsf(output) < 250.0f) {
          trim = constrain(trim + (c.kt * vhat) * dt, -TRIM_MAX, TRIM_MAX);
        }

        targetAngle = c.setpoint + trim + leanCur + stopBrakeLean;
        float err = angle - targetAngle;
        if (movingOrStopping) integral *= 0.98f;
        else if (fabsf(output) < 250.0f) integral = constrain(integral + err * dt, -c.iLimit, c.iLimit);

        pTerm = c.Kp * err;
        iTerm = c.Ki * integral;
        dTerm = c.Kd * gyroRate;
        const float vCap = VTERM_STAND_MAX + driveBlend * (VTERM_DRIVE_MAX - VTERM_STAND_MAX);
        vTerm = constrain(kvCur * vhat, -vCap, vCap);
        output = constrain(pTerm + iTerm + dTerm + vTerm, -(float)PWM_MAX, (float)PWM_MAX);
        if (fabsf(output) >= 250.0f) satCnt++;
        else satCnt = 0;

        float turnWant = trn * (float)c.turnSign * c.maxTurn * (float)c.speedPct / 100.0f;
        if (fabsf(trn) < 0.05f && fabsf(c.yawKp) > 0.001f) {
          turnWant = -c.yawKp * yawRate;
        }
        float tStep = TURN_SLEW * dt;
        turnCur += constrain(turnWant - turnCur, -tStep, tStep);
        float headroom = fmaxf(0.0f, (float)PWM_MAX - fabsf(output));
        float turnEff  = constrain(turnCur, -headroom, headroom);

        pwmL = slewPwm(prevPwmL, calcMotorDzPwm(output + turnEff, c.dzL));
        pwmR = slewPwm(prevPwmR, calcMotorDzPwm(output - turnEff, c.dzR));
        prevPwmL = pwmL;
        prevPwmR = pwmR;
        driveMotorRawSide(true,  pwmL, c.motorLDir);
        driveMotorRawSide(false, pwmR, c.motorRDir);
        lastDuty = 0.5f * (float)(pwmL + pwmR) / (float)PWM_MAX;
      } else {
        motorsOff();
        prevPwmL = 0; prevPwmR = 0;
        output = 0.0f; integral = 0.0f; vhat = 0.0f;
        leanCur = 0.0f; turnCur = 0.0f; kvCur = c.Kv; lastDuty = 0.0f;
        driveBlend = 0.0f;
        brakeTimeLeft = 0.0f;
        stopSpeed = 0.0f;
        stopTrimLeft = 0.0f;
        stopBrakeLean = 0.0f;
        if (stCode != -1 && stCode != 2) stCode = 0;
      }
    }

    TelSnap snap;
    snap.ms = nowMs; snap.ang = angle; snap.tgt = targetAngle; snap.rate = gyroRate;
    snap.out = output; snap.pTerm = pTerm; snap.iTerm = iTerm; snap.dTerm = dTerm;
    snap.vTerm = vTerm; snap.vhat = vhat; snap.trim = trim; snap.lean = leanCur;
    snap.pwmL = pwmL; snap.pwmR = pwmR; snap.dtMaxUs = gDtMaxUs; snap.st = stCode;
    snap.rawAx = ax; snap.rawAy = ay; snap.rawAz = az;
    snap.rawGx = gx; snap.rawGy = gy; snap.rawGz = gz; snap.accAng = accAngle;

    portENTER_CRITICAL(&mux);
    gTel = snap;
    if (++histDiv >= 4) { // 200 Hz / 4 = 50 Hz ring buffer
      histDiv = 0;
      uint32_t s = histSeq;
      HistSample &hs = histBuf[s % HIST_CAP];
      hs.ms = nowMs; hs.ang = angle; hs.tgt = targetAngle; hs.rate = gyroRate;
      hs.vhat = vhat; hs.p = pTerm; hs.i = iTerm; hs.d = dTerm; hs.v = vTerm;
      hs.trim = trim; hs.pwmL = (int16_t)pwmL; hs.pwmR = (int16_t)pwmR;
      hs.st = (stCode < 0) ? 0 : stCode;
      histSeq = s + 1;
    }
    portEXIT_CRITICAL(&mux);
  }
}

// ================== NVS STORAGE ==================
void loadParams() {
  Params tmp;
  if (prefs.getBytesLength("cfg") == sizeof(Params)) {
    prefs.getBytes("cfg", &tmp, sizeof(Params));
    if (tmp.magic == PARAMS_MAGIC) {
      portENTER_CRITICAL(&mux); P = tmp; portEXIT_CRITICAL(&mux);
      Serial.println("Parameter BBT8 dimuat dari NVS.");
    }
  }
  gyroOffset = prefs.getFloat("gbias", 0.0f);
  gzOffset   = prefs.getFloat("zbias", 0.0f);
}

void saveParams() {
  Params snap;
  portENTER_CRITICAL(&mux); snap = P; portEXIT_CRITICAL(&mux);
  snap.magic = PARAMS_MAGIC;
  prefs.putBytes("cfg", &snap, sizeof(Params));
  Serial.println("Parameter BBT8 tersimpan ke NVS.");
}

String slotKey(int idx) { return String("sl") + String(idx); }

bool readSlot(int idx, SlotRec &out) {
  if (idx < 0 || idx >= NUM_SLOTS) return false;
  String k = slotKey(idx);
  if (prefs.getBytesLength(k.c_str()) != sizeof(SlotRec)) return false;
  prefs.getBytes(k.c_str(), &out, sizeof(SlotRec));
  return out.magic == PARAMS_MAGIC;
}

// ================== JSON HELPERS & WEB API ==================
String buildStateJson() {
  Params c; bool manOn; int mL, mR;
  portENTER_CRITICAL(&mux);
  c = P; manOn = manualMode; mL = manualL; mR = manualR;
  portEXIT_CRITICAL(&mux);

  String j = "{\"v\":[";
  j += String(c.Kp, 1) + "," + String(c.Ki, 1) + "," + String(c.Kd, 2) + ",";
  j += String(c.Kv, 1) + "," + String(c.kt, 2) + "," + String(c.setpoint, 2) + ",";
  j += String(c.dzL) + "," + String(c.kvDrive, 1) + "," + String(c.dzR) + ",";
  j += String(c.yawKp, 2) + "," + String(c.maxLean, 2) + "," + String(c.maxTurn, 0) + ",";
  j += String(c.iLimit, 2) + "," + String(c.speedPct) + "," + String(c.remoteMs);
  j += "],\"hw\":[";
  j += String((int)c.motorLDir) + "," + String((int)c.motorRDir) + ",";
  j += String((int)c.fwdSign) + "," + String((int)c.turnSign) + ",";
  j += String((int)c.angleSign) + "," + String((int)c.pwmModeVJ) + "," + String((int)c.imuAxis);
  j += "],\"act\":" + String(activeSlot);
  j += ",\"man\":" + String(manOn ? 1 : 0) + ",\"ml\":" + String(mL) + ",\"mr\":" + String(mR);
  j += ",\"slots\":[";
  for (int i = 0; i < NUM_SLOTS; i++) {
    if (i > 0) j += ",";
    SlotRec sr;
    if (readSlot(i, sr)) {
      j += "{\"n\":\"" + String(sr.name) + "\",\"v\":[";
      j += String(sr.p.Kp, 1) + "," + String(sr.p.Ki, 1) + "," + String(sr.p.Kd, 2) + ",";
      j += String(sr.p.Kv, 1) + ",0,0," + String(sr.p.dzL) + ",0," + String(sr.p.dzR) + "]}";
    } else {
      j += "null";
    }
  }
  j += "]}";
  return j;
}

void handleCliText(String cmd); // forward decl

void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", PAGE);
  });

  // Route /status (kompatibel gaya robot_web.cpp & skrip otomatis)
  server.on("/status", HTTP_GET, []() {
    TelSnap t; Params c; bool motEn;
    portENTER_CRITICAL(&mux);
    t = gTel; c = P; motEn = motorsEnabled;
    portEXIT_CRITICAL(&mux);
    char buf[640];
    snprintf(buf, sizeof(buf),
      "{\"ms\":%lu,\"pitch\":%.2f,\"tgt\":%.2f,\"err\":%.2f,\"rate\":%.1f,"
      "\"out\":%.1f,\"P\":%.1f,\"I\":%.1f,\"D\":%.1f,\"V\":%.1f,\"vhat\":%.2f,"
      "\"trim\":%.2f,\"pwmL\":%d,\"pwmR\":%d,\"dtMax\":%lu,\"st\":%d,\"en\":%d,"
      "\"kp\":%.1f,\"ki\":%.1f,\"kd\":%.2f,\"kv\":%.1f,\"kvDrv\":%.1f,\"kt\":%.2f,"
      "\"set\":%.2f,\"dzL\":%d,\"dzR\":%d,\"yawKp\":%.2f,\"lean\":%.2f,\"mode\":%d,"
      "\"gBias\":%.3f,\"who\":%u,\"rst\":%d,"
      "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gx\":%.1f,\"gy\":%.1f,\"axis\":%d,\"aSign\":%d}",
      (unsigned long)t.ms, t.ang, t.tgt, t.ang - t.tgt, t.rate,
      t.out, t.pTerm, t.iTerm, t.dTerm, t.vTerm, t.vhat,
      t.trim, t.pwmL, t.pwmR, (unsigned long)t.dtMaxUs, (int)t.st, motEn ? 1 : 0,
      c.Kp, c.Ki, c.Kd, c.Kv, c.kvDrive, c.kt,
      c.setpoint, c.dzL, c.dzR, c.yawKp, c.maxLean, (int)c.pwmModeVJ,
      gyroOffset, (unsigned)gWhoAmI, (int)esp_reset_reason(),
      t.rawAx, t.rawAy, t.rawAz, t.rawGx, t.rawGy, (int)c.imuAxis, (int)c.angleSign);
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", buf);
  });

  // Route /command (POST atau GET, menerima perintah CLI atau kata kunci arm/stop/save)
  auto onCommand = []() {
    String body = server.hasArg("plain") ? server.arg("plain") : server.arg("c");
    body.trim();
    if (!body.length()) { server.send(400, "text/plain", "Empty command"); return; }
    handleCliText(body);
    server.send(200, "text/plain", "OK");
  };
  server.on("/command", HTTP_POST, onCommand);
  server.on("/command", HTTP_GET, onCommand);

  server.on("/api/state", HTTP_GET, []() {
    server.send(200, "application/json", buildStateJson());
  });

  server.on("/api/data", HTTP_GET, []() {
    uint32_t since = server.hasArg("since") ? (uint32_t)server.arg("since").toInt() : 0;
    uint32_t curSeq; bool motEn, manOn; int8_t stNow;
    HistSample tmp[HIST_CAP];
    int count = 0;

    portENTER_CRITICAL(&mux);
    curSeq = histSeq; motEn = motorsEnabled; manOn = manualMode; stNow = gTel.st;
    uint32_t start = (curSeq > HIST_CAP) ? (curSeq - HIST_CAP) : 0;
    if (since > start && since <= curSeq) start = since;
    for (uint32_t s = start; s < curSeq && count < 32; s++) {
      tmp[count++] = histBuf[s % HIST_CAP];
    }
    portEXIT_CRITICAL(&mux);

    String j;
    j.reserve(2048);
    j = "{\"seq\":" + String(curSeq) + ",\"armed\":" + String(motEn ? 1 : 0) +
        ",\"man\":" + String(manOn ? 1 : 0) + ",\"state\":" + String((int)stNow) +
        ",\"vbat\":0,\"s\":[";
    char row[140];
    for (int i = 0; i < count; i++) {
      if (i > 0) j += ",";
      const HistSample &h = tmp[i];
      snprintf(row, sizeof(row), "[%lu,%.2f,%.2f,%.1f,%.2f,%.1f,%.1f,%.1f,%.1f,%d,%d,%.2f,%d]",
               (unsigned long)h.ms, h.ang, h.tgt, h.rate, h.vhat,
               h.p, h.i, h.d, h.v, (int)h.pwmL, (int)h.pwmR, h.trim, (int)h.st);
      j += row;
    }
    j += "]}";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", j);
  });

  server.on("/api/set", HTTP_GET, []() {
    int k = server.arg("k").toInt();
    float v = server.arg("v").toFloat();
    portENTER_CRITICAL(&mux);
    switch (k) {
      case 0:  P.Kp       = constrain(v, 0.0f, 150.0f); break;
      case 1:  P.Ki       = constrain(v, 0.0f, 60.0f);  reqResetInt = true; break;
      case 2:  P.Kd       = constrain(v, 0.0f, 5.0f);   break;
      case 3:  P.Kv       = constrain(v, 0.0f, 40.0f);  break;
      case 4:  P.kt       = constrain(v, -1.0f, 1.0f);  break;
      case 5:  P.setpoint = constrain(v, -10.0f, 10.0f); reqResetTrim = true; break;
      case 6:  P.dzL      = constrain((int)roundf(v), 0, 180); break;
      case 7:  P.kvDrive  = constrain(v, 0.0f, 80.0f);  break;
      case 8:  P.dzR      = constrain((int)roundf(v), 0, 180); break;
      case 9:  P.yawKp    = constrain(v, -5.0f, 5.0f);  break;
      case 10: P.maxLean  = constrain(v, 0.0f, 4.0f);   break;
      case 11: P.maxTurn  = constrain(v, 0.0f, 150.0f); break;
      case 12: P.iLimit   = constrain(v, 0.0f, 5.0f);   break;
      case 13: P.speedPct = constrain((int)roundf(v), 10, 100); break;
      case 14: P.remoteMs = constrain((int)roundf(v), 200, 1500); break;
    }
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/cmd", HTTP_GET, []() {
    String c = server.arg("c");
    if (c == "arm") {
      portENTER_CRITICAL(&mux); manualMode = false; motorsEnabled = true; portEXIT_CRITICAL(&mux);
    } else if (c == "stop") {
      portENTER_CRITICAL(&mux); manualMode = false; motorsEnabled = false; driveFwdF = 0; driveTurnF = 0; portEXIT_CRITICAL(&mux);
    } else if (c == "zero") {
      reqZero = true;
    } else if (c == "recal") {
      reqCalib = true;
    } else if (c == "test") {
      portENTER_CRITICAL(&mux); manualMode = false; motorsEnabled = false; portEXIT_CRITICAL(&mux);
      reqMotorTest = true;
    } else if (c == "savenow") {
      saveParams();
    } else if (c == "reset") {
      Params def;
      portENTER_CRITICAL(&mux); P = def; reqApplyHw = true; portEXIT_CRITICAL(&mux);
    }
    server.send(200, "application/json", buildStateJson());
  });

  server.on("/api/hw", HTTP_GET, []() {
    int k = server.arg("k").toInt();
    portENTER_CRITICAL(&mux);
    motorsEnabled = false; manualMode = false;
    switch (k) {
      case 0: P.motorLDir = -P.motorLDir; break;
      case 1: P.motorRDir = -P.motorRDir; break;
      case 2: P.fwdSign   = -P.fwdSign;   break;
      case 3: P.turnSign  = -P.turnSign;  break;
      case 4: P.angleSign = -P.angleSign; gyroOffset = -gyroOffset; break;
      case 5:
        P.pwmModeVJ = (P.pwmModeVJ != 0) ? 0 : 1;
        if (P.pwmModeVJ) { P.dzL = 68;  P.dzR = 75;  P.Kp = 58.0f; P.Kd = 1.45f; P.Kv = 10.0f; }
        else             { P.dzL = 104; P.dzR = 118; P.Kp = 50.0f; P.Kd = 1.54f; P.Kv = 12.0f; }
        reqApplyHw = true;
        break;
      case 6: P.imuAxis = (P.imuAxis != 0) ? 0 : 1; reqCalib = true; break;
    }
    portEXIT_CRITICAL(&mux);
    server.send(200, "application/json", buildStateJson());
  });

  server.on("/api/drive", HTTP_GET, []() {
    float x = constrain(server.arg("x").toFloat(), -1.0f, 1.0f);
    float y = constrain(server.arg("y").toFloat(), -1.0f, 1.0f);
    portENTER_CRITICAL(&mux);
    driveTurnF  = x;
    driveFwdF   = y;
    lastDriveMs = millis();
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/manual", HTTP_GET, []() {
    bool on = server.arg("on").toInt() != 0;
    int l = constrain(server.arg("l").toInt(), -255, 255);
    int r = constrain(server.arg("r").toInt(), -255, 255);
    portENTER_CRITICAL(&mux);
    manualMode = on;
    manualL = l; manualR = r;
    if (on) motorsEnabled = false;
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/save", HTTP_GET, []() {
    int sl = server.arg("slot").toInt();
    String nm = server.arg("name");
    if (sl < 0 || sl >= NUM_SLOTS) {
      sl = 0;
      SlotRec tmp;
      for (int i = 0; i < NUM_SLOTS; i++) { if (!readSlot(i, tmp)) { sl = i; break; } }
    }
    if (!nm.length()) nm = "Profil-" + String(sl + 1);
    SlotRec sr{};
    sr.magic = PARAMS_MAGIC;
    strncpy(sr.name, nm.c_str(), sizeof(sr.name) - 1);
    portENTER_CRITICAL(&mux); sr.p = P; portEXIT_CRITICAL(&mux);
    prefs.putBytes(slotKey(sl).c_str(), &sr, sizeof(SlotRec));
    saveParams();
    activeSlot = sl;
    server.send(200, "application/json", buildStateJson());
  });

  server.on("/api/load", HTTP_GET, []() {
    int sl = server.arg("slot").toInt();
    SlotRec sr;
    if (readSlot(sl, sr)) {
      portENTER_CRITICAL(&mux); P = sr.p; reqApplyHw = true; portEXIT_CRITICAL(&mux);
      activeSlot = sl;
    }
    server.send(200, "application/json", buildStateJson());
  });

  server.on("/api/del", HTTP_GET, []() {
    int sl = server.arg("slot").toInt();
    if (sl >= 0 && sl < NUM_SLOTS) prefs.remove(slotKey(sl).c_str());
    if (activeSlot == sl) activeSlot = -1;
    server.send(200, "application/json", buildStateJson());
  });

  server.begin();
}

// ================== USB SERIAL & /command CLI ==================
void printConfig() {
  Params c;
  portENTER_CRITICAL(&mux); c = P; portEXIT_CRITICAL(&mux);
  Serial.printf("CFG: Kp=%.1f Ki=%.1f Kd=%.2f | Kv=%.1f kvDrv=%.1f kt=%.2f | set=%.2f dz=%d/%d yaw=%.2f mode=%s gBias=%.3f\n",
                c.Kp, c.Ki, c.Kd, c.Kv, c.kvDrive, c.kt, c.setpoint, c.dzL, c.dzR, c.yawKp,
                c.pwmModeVJ ? "VJ-IN" : "ENA/ENB", gyroOffset);
}

void handleCliText(String cmd) {
  cmd.trim();
  if (!cmd.length()) return;
  if (cmd == "arm")   { portENTER_CRITICAL(&mux); manualMode = false; motorsEnabled = true; portEXIT_CRITICAL(&mux); return; }
  if (cmd == "stop")  { portENTER_CRITICAL(&mux); manualMode = false; motorsEnabled = false; driveFwdF = 0; driveTurnF = 0; portEXIT_CRITICAL(&mux); return; }
  if (cmd == "save")  { saveParams(); return; }
  if (cmd == "recal") { reqCalib = true; return; }
  if (cmd == "zero")  { reqZero = true; return; }
  if (cmd.startsWith("ml")) { singleMask = 1; singlePwm = cmd.substring(2).toInt(); reqSingleTest = true; return; }
  if (cmd.startsWith("mr")) { singleMask = 2; singlePwm = cmd.substring(2).toInt(); reqSingleTest = true; return; }
  if (cmd.startsWith("zl")) { portENTER_CRITICAL(&mux); P.dzL = constrain(cmd.substring(2).toInt(), 0, 180); portEXIT_CRITICAL(&mux); printConfig(); return; }
  if (cmd.startsWith("zr")) { portENTER_CRITICAL(&mux); P.dzR = constrain(cmd.substring(2).toInt(), 0, 180); portEXIT_CRITICAL(&mux); printConfig(); return; }
  if (cmd.startsWith("nd")) { portENTER_CRITICAL(&mux); P.kvDrive = constrain(cmd.substring(2).toFloat(), 0.0f, 80.0f); portEXIT_CRITICAL(&mux); printConfig(); return; }
  if (cmd.startsWith("mode")) {
    int m = cmd.substring(4).toInt();
    portENTER_CRITICAL(&mux); P.pwmModeVJ = (m != 0) ? 1 : 0; reqApplyHw = true; portEXIT_CRITICAL(&mux);
    printConfig(); return;
  }

  char ch = cmd.charAt(0);
  float val = (cmd.length() > 1) ? cmd.substring(1).toFloat() : 0.0f;
  switch (ch) {
    case 'p': portENTER_CRITICAL(&mux); P.Kp = constrain(val, 0.0f, 150.0f); portEXIT_CRITICAL(&mux); break;
    case 'i': portENTER_CRITICAL(&mux); P.Ki = constrain(val, 0.0f, 60.0f);  portEXIT_CRITICAL(&mux); reqResetInt = true; break;
    case 'd': portENTER_CRITICAL(&mux); P.Kd = constrain(val, 0.0f, 5.0f);   portEXIT_CRITICAL(&mux); break;
    case 'n': portENTER_CRITICAL(&mux); P.Kv = constrain(val, 0.0f, 40.0f);  portEXIT_CRITICAL(&mux); break;
    case 'j': portENTER_CRITICAL(&mux); P.kt = constrain(val, -1.0f, 1.0f);  portEXIT_CRITICAL(&mux); break;
    case 's': portENTER_CRITICAL(&mux); P.setpoint = constrain(val, -10.0f, 10.0f); portEXIT_CRITICAL(&mux); reqResetTrim = true; break;
    case 'a': portENTER_CRITICAL(&mux); P.maxLean = constrain(val, 0.0f, 4.0f); portEXIT_CRITICAL(&mux); break;
    case 't': portENTER_CRITICAL(&mux); P.maxTurn = constrain(val, 0.0f, 150.0f); portEXIT_CRITICAL(&mux); break;
    case 'y': portENTER_CRITICAL(&mux); P.yawKp = constrain(val, -5.0f, 5.0f); portEXIT_CRITICAL(&mux); break;
    case 'z': { int dz = constrain((int)val, 0, 180); portENTER_CRITICAL(&mux); P.dzL = dz; P.dzR = dz; portEXIT_CRITICAL(&mux); break; }
    case 'h': reqZero = true; return;
    case 'o': reqCalib = true; return;
    case 'm': reqMotorTest = true; return;
    case 'e': portENTER_CRITICAL(&mux); motorsEnabled = !motorsEnabled; manualMode = false; portEXIT_CRITICAL(&mux); return;
    case 'l': serialLog = !serialLog; return;
    case 'r': rawLog = !rawLog; return;
    case 'f': saveParams(); break;
    case 'c': break;
  }
  printConfig();
}

// ================== SETUP & LOOP ==================
void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.println("\n=== BalanceBot BBT8 WiFi (MPU6050 + L298N Dual-Mode) ===");

  prefs.begin("sbrwifi", false);
  loadParams();

  configureMotorPins(P.pwmModeVJ != 0);
  motorsOff();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  delay(80);
  setupMPU();
  delay(150);
  // Keep the stored calibration at boot. First boot can calibrate in RAM.
  if (!prefs.isKey("gbias") || !prefs.isKey("zbias")) {
    calibrateGyro(P.angleSign, P.imuAxis, true);
    biasDirty = false;
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
  WiFi.setTxPower(WIFI_POWER_11dBm); // kurangi puncak arus WiFi agar ESP32 tidak brownout saat motor balik arah
  setupWebServer();
  Serial.printf("WiFi AP siap: SSID='%s' PASS='%s' | Buka http://%s\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());

  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, 5, nullptr, 1);
  printConfig();
}

void loop() {
  server.handleClient();

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuf.length()) handleCliText(serialBuf);
      serialBuf = "";
    } else if (serialBuf.length() < 32) {
      serialBuf += c;
    }
  }

  if (biasDirty) {
    biasDirty = false;
    prefs.putFloat("gbias", gyroOffset);
    prefs.putFloat("zbias", gzOffset);
  }

  uint32_t now = millis();
  if ((serialLog || rawLog) && now - lastPrint >= 100) {
    lastPrint = now;
    TelSnap t;
    portENTER_CRITICAL(&mux); t = gTel; gDtMaxUs = 0; portEXIT_CRITICAL(&mux);
    if (rawLog) {
      Serial.printf("RAW: acc=%.2f ax=%.2f ay=%.2f az=%.2f gx=%.1f gz=%.1f\n",
                    t.accAng, t.rawAx, t.rawAy, t.rawAz, t.rawGx, t.rawGz);
    } else {
      Serial.printf("%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%d,%d,%lu,%d\n",
                    (unsigned long)t.ms, t.ang, t.tgt, t.rate, t.out,
                    t.pTerm, t.iTerm, t.dTerm, t.vTerm, t.vhat, t.trim,
                    t.pwmL, t.pwmR, (unsigned long)t.dtMaxUs, (int)t.st);
    }
  }
  delay(2);
}
