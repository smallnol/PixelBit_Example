/*
 * UNO R3 + BMP73T104 + 1×VL53L0X（正前）｜Pi-slave 馬達 + 前方避障
 *
 * ※ 2026-11-25：改為僅 1 顆正前 VL53（不再用左前／右前／正後）。
 *
 * 接線：
 *   ESP32 GPIO17 (TX2) → UNO D10（SoftwareSerial RX，收 F/L/R/Z/S/X）
 *   UNO D11 (SoftSerial TX) → ESP32 GPIO16（回傳 O:mm）
 *   GND 共地
 *
 * VL53L0X 正前（單顆）：
 *   VCC→UNO 5V、GND→GND、SDA→A4、SCL→A5
 *   XSHUT：不接（懸空即可；單顆用預設 0x29，不必改址）
 *
 * 庫：Wire、BMP73T104、SoftwareSerial、Pololu VL53L0X
 * USB 監看：115200
 */
#include <Wire.h>
#include <BMP73T104.h>
#include <SoftwareSerial.h>
#include <VL53L0X.h>
#include <ctype.h>

SoftwareSerial piSerial(10, 11); // RX=D10 <- ESP32 TX；TX=D11 -> ESP32 RX

const unsigned long CMD_TIMEOUT_MS = 1200;
const unsigned long CMD_REFRESH_MS = 250;
const unsigned long TOF_TELEM_MS = 200;
const unsigned long SOFT_RAMP_MS = 30;

const uint16_t AVOID_MM = 250;
const uint16_t TOF_FAIL_MM = 8190;
// 距離校正：實際 ≈ 讀值 + TOF_OFFSET_MM
// 例：尺量 150mm、序列 171~174 → 偏高約 22mm → 設 -22
// 改完請重燒 UNO；再尺量一次微調
const int16_t TOF_OFFSET_MM = -22;

// 實機靜摩擦大：速度太低會「完全不動，用手撥才慢慢轉」→ 需要夠大起步扭力
const int BASE_FORWARD_SPEED = 72;
const int FWD_KICK_SPEED = 92;      // 起步瞬間加大，克服靜摩擦
const unsigned long FWD_KICK_MS = 280;
const int FWD_ADD_L = 0;
const int FWD_ADD_R = 0;
const int BASE_TURN_SPEED = 88;
const int BASE_TURN_INNER = 20;
const int BASE_SPIN_SPEED = 60;
const unsigned int MOTOR_CMD_GAP_US = 4000;
// 測馬達時可暫關避障，避免壞掉的 VL53 誤報過近把 F 改成 S
const bool ENABLE_TOF_AVOID = true;

// ※ 暫時繞過左前故障：只驅動後輪（M1 左後、M2 右後）；前輪 M3/M4 強制停
BMP73T104 myM1(2, DCMotor); // 左後 ← 前進使用
BMP73T104 myM2(2, DCMotor); // 右後 ← 前進／右轉使用
BMP73T104 myM3(2, DCMotor); // 右前（停用）
BMP73T104 myM4(2, DCMotor); // 左前（停用／故障）

const float TRIM_M1 = 1.12;
const float TRIM_M2 = 1.12;
const float TRIM_M3 = 1.00;
const float TRIM_M4 = 1.00;
const int DIR_M1 = 1;
const int DIR_M2 = 1;
const int DIR_M3 = 1;
const int DIR_M4 = 1;
const bool REAR_DRIVE_ONLY = true;  // true：前進後兩輪；右轉只右後

enum Cmd : char {
  CMD_NONE = 0,
  CMD_FORWARD = 'F',
  CMD_LEFT = 'L',
  CMD_RIGHT = 'R',
  CMD_SPIN = 'Z',
  CMD_STOP = 'S',
  CMD_BRAKE = 'X',
};

char requestedCmd = CMD_STOP;
char activeCmd = CMD_STOP;
unsigned long lastCmdTime = 0;
unsigned long lastApplyTime = 0;
unsigned long lastTelemTime = 0;
unsigned long lastRampTime = 0;
unsigned long forwardKickUntil = 0;

int curLeft = 0;
int curRight = 0;
int tgtLeft = 0;
int tgtRight = 0;
bool emergencyHold = false;

VL53L0X tof;
uint16_t tofMm = TOF_FAIL_MM;
bool tofOk = false;

void setSingleMotorSafe(BMP73T104 &motor, int rawSpeed, float trim, int dir) {
  int targetSpeed = constrain((int)(rawSpeed * trim * dir), -100, 100);
  motor.dcMotorRun(targetSpeed);
  delayMicroseconds(MOTOR_CMD_GAP_US);
}

void stopFrontMotors() {
  myM3.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM4.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  setSingleMotorSafe(myM3, 0, TRIM_M3, DIR_M3);
  setSingleMotorSafe(myM4, 0, TRIM_M4, DIR_M4);
}

// leftRear=M1, rightRear=M2；前輪一律 0
void applyRearDrive(int leftRear, int rightRear) {
  myM1.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM2.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  setSingleMotorSafe(myM1, leftRear, TRIM_M1, DIR_M1);
  setSingleMotorSafe(myM2, rightRear, TRIM_M2, DIR_M2);
  if (REAR_DRIVE_ONLY) {
    stopFrontMotors();
  } else {
    setSingleMotorSafe(myM4, leftRear, TRIM_M4, DIR_M4);
    setSingleMotorSafe(myM3, rightRear, TRIM_M3, DIR_M3);
  }
}

void setLeftMotors(int speed) {
  // 相容舊呼叫：後驅模式下只動左後
  applyRearDrive(speed, curRight);
}

void setRightMotors(int speed) {
  applyRearDrive(curLeft, speed);
}

void clearMotorFaults() {
  myM1.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM2.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM3.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM4.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
}

void emergencyBrake() {
  myM1.dcMotorBrake();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM2.dcMotorBrake();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM3.dcMotorBrake();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM4.dcMotorBrake();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  curLeft = curRight = tgtLeft = tgtRight = 0;
  lastApplyTime = millis();
  emergencyHold = true;
}

void cmdToTargets(char cmd, int &L, int &R) {
  switch (cmd) {
    case CMD_FORWARD: {
      int spd = BASE_FORWARD_SPEED;
      if (millis() < forwardKickUntil) {
        spd = FWD_KICK_SPEED;
      }
      L = constrain(spd + FWD_ADD_L, -100, 100);
      R = constrain(spd + FWD_ADD_R, -100, 100);
      break;
    }
    case CMD_LEFT:
      // 後驅：只推右後 → 車頭往左
      if (REAR_DRIVE_ONLY) {
        L = 0;
        R = BASE_TURN_SPEED;
      } else {
        L = BASE_TURN_INNER;
        R = BASE_TURN_SPEED;
      }
      break;
    case CMD_RIGHT:
      // 後驅：只推左後 → 車頭往右（若改推右後反而會往左）
      if (REAR_DRIVE_ONLY) {
        L = BASE_TURN_SPEED;
        R = 0;
      } else {
        L = BASE_TURN_SPEED;
        R = BASE_TURN_INNER;
      }
      break;
    case CMD_SPIN:
      L = -BASE_SPIN_SPEED;
      R = BASE_SPIN_SPEED;
      break;
    case CMD_BRAKE:
    case CMD_STOP:
    default:
      L = 0;
      R = 0;
      break;
  }
}

int stepToward(int cur, int tgt, int step) {
  if (cur < tgt) return min(cur + step, tgt);
  if (cur > tgt) return max(cur - step, tgt);
  return cur;
}

void softApplyTargets(bool force) {
  unsigned long now = millis();
  if (!force && (now - lastRampTime < SOFT_RAMP_MS)) return;
  lastRampTime = now;

  // 前進中持續刷新 kick 目標
  if (activeCmd == CMD_FORWARD) {
    cmdToTargets(CMD_FORWARD, tgtLeft, tgtRight);
  }

  int step = 18;
  if (activeCmd == CMD_FORWARD) {
    step = (millis() < forwardKickUntil) ? 30 : 14;
  } else if (activeCmd == CMD_LEFT || activeCmd == CMD_RIGHT || activeCmd == CMD_SPIN) {
    step = 26;
  }
  if ((curLeft > 0 && tgtLeft < 0) || (curLeft < 0 && tgtLeft > 0)) {
    tgtLeft = 0;
  }
  if ((curRight > 0 && tgtRight < 0) || (curRight < 0 && tgtRight > 0)) {
    tgtRight = 0;
  }

  int nL = stepToward(curLeft, tgtLeft, step);
  int nR = stepToward(curRight, tgtRight, step);
  if (nL == curLeft && nR == curRight && !force) return;

  applyRearDrive(nL, nR);
  curLeft = nL;
  curRight = nR;
  lastApplyTime = now;

  static int lastLogL = 9999;
  static int lastLogR = 9999;
  if (nL != lastLogL || nR != lastLogR) {
    Serial.print(F("REAR L(M1)="));
    Serial.print(nL);
    Serial.print(F(" R(M2)="));
    Serial.print(nR);
    Serial.println(F(" | front=OFF"));
    lastLogL = nL;
    lastLogR = nR;
  }
}

void setActiveCommand(char cmd, bool force) {
  if (cmd == CMD_BRAKE) {
    emergencyBrake();
    activeCmd = CMD_BRAKE;
    requestedCmd = CMD_BRAKE;
    return;
  }

  emergencyHold = false;
  if (force && (activeCmd == CMD_STOP || activeCmd == CMD_BRAKE) &&
      (cmd == CMD_FORWARD || cmd == CMD_LEFT || cmd == CMD_RIGHT || cmd == CMD_SPIN)) {
    clearMotorFaults();
    Serial.println(F("cleared OCP before move"));
  }

  if (cmd == CMD_FORWARD && activeCmd != CMD_FORWARD) {
    forwardKickUntil = millis() + FWD_KICK_MS;
    Serial.println(F("FWD kick start"));
  }
  if (cmd != CMD_FORWARD) {
    forwardKickUntil = 0;
  }

  activeCmd = cmd;
  cmdToTargets(cmd, tgtLeft, tgtRight);
  if (cmd == CMD_STOP) {
    softApplyTargets(true);
  } else if (force) {
    // 起步直接跳到較高 PWM，避免慢爬升推不動
    if (cmd == CMD_FORWARD) {
      curLeft = 0;
      curRight = 0;
    }
    softApplyTargets(true);
  }
}

bool isValidCmd(char c) {
  return c == CMD_FORWARD || c == CMD_LEFT || c == CMD_RIGHT ||
         c == CMD_SPIN || c == CMD_STOP || c == CMD_BRAKE;
}

uint16_t readTofMm() {
  if (!tofOk) return TOF_FAIL_MM;
  uint16_t mm = tof.readRangeSingleMillimeters();
  if (tof.timeoutOccurred() || mm == 0) return TOF_FAIL_MM;
  if (mm >= TOF_FAIL_MM) return TOF_FAIL_MM;
  int32_t corrected = (int32_t)mm + (int32_t)TOF_OFFSET_MM;
  if (corrected < 1) corrected = 1;
  if (corrected >= (int32_t)TOF_FAIL_MM) return TOF_FAIL_MM;
  return (uint16_t)corrected;
}

void pollTof() {
  tofMm = readTofMm();
}

void sendTofTelemetry() {
  // O:正前mm（單顆）
  piSerial.print(F("O:"));
  piSerial.println(tofMm);
  Serial.print(F("O:"));
  Serial.println(tofMm);
}

char applyObstacleOverride(char cmd) {
  if (cmd == CMD_BRAKE) return CMD_BRAKE;
  if (cmd != CMD_FORWARD) return cmd;
  if (!ENABLE_TOF_AVOID || !tofOk) return cmd;
  // 忽略失效／異常值，避免壞 VL53 讓前進永遠不動
  if (tofMm >= TOF_FAIL_MM || tofMm < 20) return cmd;
  if (tofMm < AVOID_MM) {
    Serial.print(F("AVOID: front "));
    Serial.print(tofMm);
    Serial.println(F("mm -> S"));
    return CMD_STOP;
  }
  return CMD_FORWARD;
}

void pollPiCommands() {
  static char buf[16];
  static uint8_t idx = 0;

  while (piSerial.available() > 0) {
    char c = piSerial.read();
    if (c == '\n' || c == '\r') {
      if (idx == 0) continue;
      buf[idx] = '\0';
      idx = 0;

      char cmd = 0;
      for (uint8_t i = 0; buf[i] != '\0'; i++) {
        char u = toupper(buf[i]);
        if (isValidCmd(u)) {
          cmd = u;
          break;
        }
      }
      if (cmd == 0) continue;

      lastCmdTime = millis();
      requestedCmd = cmd;

      char execCmd = applyObstacleOverride(cmd);
      bool force = (execCmd != activeCmd) || (cmd == CMD_BRAKE);
      setActiveCommand(execCmd, force);

      static char lastLogReq = 0;
      static char lastLogExec = 0;
      if (cmd != lastLogReq || execCmd != lastLogExec || cmd == CMD_BRAKE) {
        Serial.print(F("CMD req="));
        Serial.write(cmd);
        Serial.print(F(" exec="));
        Serial.write(execCmd);
        Serial.println();
        lastLogReq = cmd;
        lastLogExec = execCmd;
      }
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = c;
    } else {
      idx = 0;
    }
  }
}

bool initFrontTof() {
  // 單顆：不控 XSHUT，直接用預設位址 0x29
  delay(50);
  tof.setTimeout(500);
  if (!tof.init()) {
    Serial.println(F("VL53 front init FAIL"));
    tofOk = false;
    return false;
  }

  uint16_t probe = 65535;
  for (uint8_t t = 0; t < 3; t++) {
    probe = tof.readRangeSingleMillimeters();
    if (!tof.timeoutOccurred() && probe > 0 && probe < 8000) break;
    delay(30);
  }
  Serial.print(F("VL53 front OK addr=0x29 probe="));
  Serial.print(probe);
  Serial.println(F(" mm"));
  tofOk = true;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(400);

  Wire.begin();
  Wire.setClock(100000);
  delay(100);

  Serial.println(F("=== UNO Pi-slave + 1xVL53 正前 ==="));
  if (!initFrontTof()) {
    Serial.println(F("警告：正前 VL53 失敗，避障停用（馬達仍可用）"));
  }

  piSerial.begin(9600);
  delay(50);

  myM1.begin(M1); delay(80);
  myM2.begin(M2); delay(80);
  myM3.begin(M3); delay(80);
  myM4.begin(M4); delay(80);
  clearMotorFaults();
  emergencyBrake();
  emergencyHold = false;
  activeCmd = CMD_STOP;
  requestedCmd = CMD_STOP;
  lastCmdTime = millis();

  Serial.print(F("命令 F/L/R/Z/S/X｜O:正前mm｜AVOID "));
  Serial.print(AVOID_MM);
  Serial.print(F("｜offset "));
  Serial.print(TOF_OFFSET_MM);
  Serial.println(F("mm｜僅 F 避障"));
}

void loop() {
  static unsigned long lastFaultClear = 0;

  pollPiCommands();
  pollTof();

  if (!emergencyHold && requestedCmd == CMD_FORWARD) {
    char execCmd = applyObstacleOverride(requestedCmd);
    if (execCmd != activeCmd) {
      setActiveCommand(execCmd, true);
    }
  }

  if (millis() - lastTelemTime >= TOF_TELEM_MS) {
    lastTelemTime = millis();
    sendTofTelemetry();
  }

  if (activeCmd != CMD_STOP && activeCmd != CMD_BRAKE &&
      (millis() - lastCmdTime > CMD_TIMEOUT_MS)) {
    Serial.println(F("Pi 命令逾時 -> 緊急煞停"));
    emergencyBrake();
    activeCmd = CMD_STOP;
    requestedCmd = CMD_STOP;
  }

  if (!emergencyHold) {
    softApplyTargets(false);
  }

  if (activeCmd == CMD_FORWARD || activeCmd == CMD_LEFT ||
      activeCmd == CMD_RIGHT || activeCmd == CMD_SPIN) {
    if (millis() - lastApplyTime >= CMD_REFRESH_MS) {
      softApplyTargets(true);
    }
    if (millis() - lastFaultClear > 1000) {
      clearMotorFaults();
      lastFaultClear = millis();
    }
  }
}
