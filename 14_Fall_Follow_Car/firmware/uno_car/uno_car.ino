/*
 * UNO R3 + BMP73T104 + 1×VL53L0X（正前）｜Pi-slave 馬達 + 前方避障
 *
 * ※ 2026-11-25：改為僅 1 顆正前 VL53（不再用左前／右前／正後）。
 *
 * 接線：
 *   ESP32 GPIO17 (TX2) → UNO D10（SoftwareSerial RX，收 F/B/L/R/A/D/Z/V/S/X）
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

// 正前避障提早停（緩衝）；VL53L0X 有效約 2m，用 450mm 而非更遠
const uint16_t AVOID_MM = 450;
const uint16_t TOF_FAIL_MM = 8190;
// 距離校正：實際 ≈ 讀值 + TOF_OFFSET_MM
// 原 -22；實測又偏高約 11mm → 再減 11 → -33
// 改完請重燒 UNO；再尺量一次微調
const int16_t TOF_OFFSET_MM = -33;

// F≈70
// L/R 跟隨置中：人在左→只轉右側輪、左側停；人在右→只轉左側輪、右側停
//   （避免兩側同向造成「邊轉邊往前衝」）
// A/D 手動大力轉：外側75/內側-40
// Z 搜尋自轉要慢，避免鏡頭糊掉找不到人
const int BASE_FORWARD_SPEED = 70;
const int BASE_REVERSE_SPEED = 60;
const int FWD_ADD_L = 0;
const int FWD_ADD_R = 0;
const int BASE_TURN_SPEED = 60;   // 跟隨置中外側（+5）
const int BASE_TURN_INNER = 0;    // 內側停轉
const int BASE_HARD_TURN_SPEED = 75;
const int BASE_HARD_TURN_INNER = -40;
const int BASE_SPIN_SPEED = 68;   // pulse 短轉需夠扭力；手動／搜尋 Z/V 共用
const unsigned int MOTOR_CMD_GAP_US = 4000;
// 測馬達時可暫關避障，避免壞掉的 VL53 誤報過近把 F 改成 S
const bool ENABLE_TOF_AVOID = true;

// 實車通道對應（已用行為校正）：
//   M1=左後、M2=右前、M3=右後、M4=左前
BMP73T104 myM1(2, DCMotor); // 左後
BMP73T104 myM2(2, DCMotor); // 右前
BMP73T104 myM3(2, DCMotor); // 右後
BMP73T104 myM4(2, DCMotor); // 左前

const float TRIM_M1 = 1.10;
const float TRIM_M2 = 1.08;
const float TRIM_M3 = 1.08;
const float TRIM_M4 = 1.10;
const int DIR_M1 = 1;
const int DIR_M2 = 1;
const int DIR_M3 = 1;
const int DIR_M4 = 1;

enum Cmd : char {
  CMD_NONE = 0,
  CMD_FORWARD = 'F',
  CMD_REVERSE = 'B',
  CMD_LEFT = 'L',
  CMD_RIGHT = 'R',
  CMD_HARD_LEFT = 'A',
  CMD_HARD_RIGHT = 'D',
  CMD_SPIN = 'Z',      // 正轉
  CMD_SPIN_REV = 'V',  // 反轉
  CMD_STOP = 'S',
  CMD_BRAKE = 'X',
};

char requestedCmd = CMD_STOP;
char activeCmd = CMD_STOP;
unsigned long lastCmdTime = 0;
unsigned long lastApplyTime = 0;
unsigned long lastTelemTime = 0;
unsigned long lastRampTime = 0;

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

void setLeftMotors(int speed) {
  myM1.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM4.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  setSingleMotorSafe(myM1, speed, TRIM_M1, DIR_M1);
  setSingleMotorSafe(myM4, speed, TRIM_M4, DIR_M4);
}

void setRightMotors(int speed) {
  myM2.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  myM3.clearOverCurrent();
  delayMicroseconds(MOTOR_CMD_GAP_US);
  setSingleMotorSafe(myM2, speed, TRIM_M2, DIR_M2);
  setSingleMotorSafe(myM3, speed, TRIM_M3, DIR_M3);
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
      L = constrain(BASE_FORWARD_SPEED + FWD_ADD_L, -100, 100);
      R = constrain(BASE_FORWARD_SPEED + FWD_ADD_R, -100, 100);
      break;
    }
    case CMD_REVERSE:
      L = -BASE_REVERSE_SPEED;
      R = -BASE_REVERSE_SPEED;
      break;
    case CMD_LEFT:
      // 人在畫面左側 → 左轉：左輪停、右輪前進
      L = BASE_TURN_INNER;   // 0
      R = BASE_TURN_SPEED;
      break;
    case CMD_RIGHT:
      // 人在畫面右側 → 右轉：右輪停、左輪前進
      L = BASE_TURN_SPEED;
      R = BASE_TURN_INNER;   // 0
      break;
    case CMD_HARD_LEFT:
      L = BASE_HARD_TURN_INNER;
      R = BASE_HARD_TURN_SPEED;
      break;
    case CMD_HARD_RIGHT:
      L = BASE_HARD_TURN_SPEED;
      R = BASE_HARD_TURN_INNER;
      break;
    case CMD_SPIN:
      L = -BASE_SPIN_SPEED;
      R = BASE_SPIN_SPEED;
      break;
    case CMD_SPIN_REV:
      L = BASE_SPIN_SPEED;
      R = -BASE_SPIN_SPEED;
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

  // 轉向／自轉爬升放慢；換向先踩 0，但不可改寫 tgt（否則 Z 左輪目標會永遠卡在 0）
  int step = 10;
  if (activeCmd == CMD_FORWARD || activeCmd == CMD_REVERSE) {
    step = 10;
  } else if (activeCmd == CMD_LEFT || activeCmd == CMD_RIGHT) {
    step = 8;   // 慢爬升，置中較穩
  } else if (activeCmd == CMD_HARD_LEFT || activeCmd == CMD_HARD_RIGHT) {
    step = 14;
  } else if (activeCmd == CMD_SPIN || activeCmd == CMD_SPIN_REV) {
    step = 18;  // pulse 短轉要快爬升，否則轉不動就進 settle
  }
  int desireL = tgtLeft;
  int desireR = tgtRight;
  if ((curLeft > 0 && desireL < 0) || (curLeft < 0 && desireL > 0)) {
    desireL = 0;
  }
  if ((curRight > 0 && desireR < 0) || (curRight < 0 && desireR > 0)) {
    desireR = 0;
  }

  int nL = stepToward(curLeft, desireL, step);
  int nR = stepToward(curRight, desireR, step);
  if (nL == curLeft && nR == curRight && !force) return;

  setLeftMotors(nL);
  setRightMotors(nR);
  curLeft = nL;
  curRight = nR;
  lastApplyTime = now;

  static int lastLogL = 9999;
  static int lastLogR = 9999;
  if (nL != lastLogL || nR != lastLogR) {
    Serial.print(F("LEFT="));
    Serial.print(nL);
    Serial.print(F(" RIGHT="));
    Serial.print(nR);
    Serial.println(F(" | 4WD"));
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
      (cmd == CMD_FORWARD || cmd == CMD_REVERSE || cmd == CMD_LEFT ||
       cmd == CMD_RIGHT || cmd == CMD_HARD_LEFT || cmd == CMD_HARD_RIGHT ||
       cmd == CMD_SPIN || cmd == CMD_SPIN_REV)) {
    clearMotorFaults();
    Serial.println(F("cleared OCP before move"));
  }

  activeCmd = cmd;
  cmdToTargets(cmd, tgtLeft, tgtRight);
  // 自轉：直接到位（pulse 短轉若軟爬升會轉不動）
  if (cmd == CMD_SPIN || cmd == CMD_SPIN_REV) {
    setLeftMotors(tgtLeft);
    setRightMotors(tgtRight);
    curLeft = tgtLeft;
    curRight = tgtRight;
    lastApplyTime = millis();
    lastRampTime = millis();
    return;
  }
  if (cmd == CMD_STOP) {
    softApplyTargets(true);
  } else if (force) {
    softApplyTargets(true);
  }
}

bool isValidCmd(char c) {
  return c == CMD_FORWARD || c == CMD_REVERSE || c == CMD_LEFT || c == CMD_RIGHT ||
         c == CMD_HARD_LEFT || c == CMD_HARD_RIGHT ||
         c == CMD_SPIN || c == CMD_SPIN_REV || c == CMD_STOP || c == CMD_BRAKE;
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

  Serial.print(F("命令 F/B/L/R/A/D/Z/V/S/X｜O:正前mm｜AVOID "));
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

  if (activeCmd == CMD_FORWARD || activeCmd == CMD_REVERSE || activeCmd == CMD_LEFT ||
      activeCmd == CMD_RIGHT || activeCmd == CMD_HARD_LEFT || activeCmd == CMD_HARD_RIGHT ||
      activeCmd == CMD_SPIN || activeCmd == CMD_SPIN_REV) {
    if (millis() - lastApplyTime >= CMD_REFRESH_MS) {
      softApplyTargets(true);
    }
    if (millis() - lastFaultClear > 1000) {
      clearMotorFaults();
      lastFaultClear = millis();
    }
  }
}
