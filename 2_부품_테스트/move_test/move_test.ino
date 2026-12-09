/*
 * 카트 한 칸 이동 / 회전 테스트 (자이로 + 컬러센서 + 적외선)
 *
 * 시리얼 모니터: 9600bps, "새 줄"
 *   f : 앞으로 한 칸 (자이로로 똑바로 가다가, 컬러센서로 검은 테이프를 지나면 칸 중앙에 정지)
 *   r : 오른쪽 90도      l : 왼쪽 90도      u : 뒤로 돌기 (180도)
 *   여러 글자를 한 번에 입력하면 차례대로 실행  예) ffrff
 *   + / - : 테이프를 지난 뒤 더 가는 시간 50ms 늘리기/줄이기
 *   s : 센서값 보기 (밝기 C, 자이로 각도, 적외선)
 *   g : 자이로 영점 다시 잡기 (가만히 두고)
 *
 * 카트를 칸 한가운데에, 칸 경계선(테이프)과 나란히 놓고 시작하세요.
 */
#include <Wire.h>
#include <Servo.h>

// ===================== 모터 설정 (A, B 공통) =====================
const int PIN_SERVO_L = 13, PIN_SERVO_R = 12;
const int DIR_L = +1, DIR_R = -1;
const int STOP_L = 1500, STOP_R = 1500;

const int DRIVE_US   = 70;     // 직진 속도 (정지값 기준 ±µs)
const int TURN_US    = 60;     // 회전 속도
const int TURN_EARLY = 5;      // 목표 각도보다 몇 도 일찍 멈출지 (관성 보정, gyro_test의 90-멈춤각도)
const float STEER_K  = 6.0;    // 직진 중 방향 보정 세기 (1도 틀어질 때 바퀴 속도 % 차이)
const int DRIVE_PCT  = 65;     // 주행 속도 % (85 = 예전 속도). game_cart와 같은 값으로!
const float SLOW     = 85.0 / DRIVE_PCT;


// ===================== 컬러센서 / 자이로 (카트별 설정) =====================
const char CART = 'B';         // 올릴 카트: 'A' 또는 'B'  ← 이 한 글자만 바꾸세요
const int PIN_S2 = A1, PIN_S3 = A2, PIN_OUT = A3;

// 카트 A: 테이프 19.9 / 꺼진 칸 37.8,  자이로 반대 방향
const float TAPE_A = 32.0;   const int GYRO_A = -1;   const int CENTER_A = 1100;
// 카트 B: 테이프 234 (주행 중 약 320) / 꺼진 칸 448,  확인: 한 칸 이동 OK
const float TAPE_B = 370.0;  const int GYRO_B = -1;   const int CENTER_B = 1050;
// ↑ CENTER는 85% 속도에서 잰 값. 아래에서 SLOW를 곱해 지금 속도에 맞춤 (game_cart: A 1440, B 1370)

const float TAPE_C_MAX = (CART == 'A') ? TAPE_A : TAPE_B;   // C가 이보다 작으면 검은 테이프
const int   GYRO_SIGN  = (CART == 'A') ? GYRO_A : GYRO_B;
int centerMs = ((CART == 'A') ? CENTER_A : CENTER_B) * SLOW;  // 테이프를 지난 뒤 칸 중앙까지 더 가는 시간 (+/- 로 조정)

// ===================== 적외선 (앞 물체 감지) =====================
const bool USE_IR = true;
const int PIN_IR_LED = 9, PIN_IR_RX = 3;

// =================================================================
Servo servoL, servoR;
const int MPU = 0x68;
float biasZ = 0, angle = 0;    // 누적 각도 (왼쪽 +, 오른쪽 -)
float targetHeading = 0;       // 지금 바라봐야 하는 각도 (0, ±90, ±180 ...)
unsigned long lastUs = 0;
bool streaming = false;

// ---------------- 모터 ----------------
void drive(int l, int r) {     // -100 ~ 100 (앞으로 +)
  l = constrain(l, -100, 100); r = constrain(r, -100, 100);
  servoL.writeMicroseconds(STOP_L + DIR_L * DRIVE_US * l / 100);
  servoR.writeMicroseconds(STOP_R + DIR_R * DRIVE_US * r / 100);
}
void spin(int dir) {           // +1 오른쪽, -1 왼쪽 (TURN_US 속도)
  servoL.writeMicroseconds(STOP_L + DIR_L * TURN_US * dir);
  servoR.writeMicroseconds(STOP_R - DIR_R * TURN_US * dir);
}
void stopMotors() { servoL.writeMicroseconds(STOP_L); servoR.writeMicroseconds(STOP_R); }

// ---------------- 자이로 ----------------
bool mpuInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(3); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0); Wire.endTransmission();
  return true;
}
float rawZ() {
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  if (Wire.available() < 2) return 0;
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v / 131.0;
}
void calibrate() {
  stopMotors();
  Serial.println(F("자이로 영점 잡는 중... 움직이지 마세요"));
  delay(500);
  float sum = 0;
  for (int i = 0; i < 500; i++) { sum += rawZ(); delay(3); }
  biasZ = sum / 500;
  angle = 0; targetHeading = 0; lastUs = micros();
  Serial.println(F("영점 완료"));
}
void updateAngle() {
  unsigned long now = micros();
  float dt = (now - lastUs) / 1e6;
  lastUs = now;
  float rate = GYRO_SIGN * (rawZ() - biasZ);
  if (abs(rate) < 0.3) rate = 0;
  angle += rate * dt;
}

// ---------------- 센서 ----------------
float readClear() {
  digitalWrite(PIN_S2, HIGH); digitalWrite(PIN_S3, LOW);
  unsigned long p = pulseIn(PIN_OUT, LOW, 20000);
  return p ? 10000.0 / p : 0;
}
bool irBlocked() {
  if (!USE_IR) return false;
  tone(PIN_IR_LED, 38000, 8);
  delay(1);
  bool hit = digitalRead(PIN_IR_RX) == LOW;
  delay(1);
  return hit;
}

// ---------------- 동작 ----------------
// 자이로로 방향을 유지하면서 직진. 테이프를 지나면 centerMs만큼 더 가서 정지
bool forwardOneTile() {
  unsigned long t0 = millis(), lastIr = 0;
  byte phase = 0;              // 0: 테이프 찾는 중, 1: 테이프 위, 2: 테이프 지남
  byte dark = 0, bright = 0, irHits = 0;
  unsigned long passedAt = 0;

  while (true) {
    updateAngle();
    float err = angle - targetHeading;           // + 이면 왼쪽으로 틀어짐
    if (abs(err) > 45) {                        // 보정할수록 더 틀어짐 = 자이로 방향이 반대
      stopMotors();
      Serial.println(F("  방향이 45도 이상 틀어져서 정지! 자이로 방향(GYRO_SIGN)을 확인하세요"));
      return false;
    }
    int corr = (int)(STEER_K * err);
    drive(DRIVE_PCT + corr, DRIVE_PCT - corr);  // 좌우 바퀴로 방향 보정

    float c = readClear();
    if (phase == 0) {
      dark = (c < TAPE_C_MAX) ? dark + 1 : 0;
      if (dark >= 2) { phase = 1; Serial.print(F("  테이프 감지 ")); Serial.print(millis() - t0);
                       Serial.print(F("ms (밝기 ")); Serial.print(c, 1); Serial.println(F(")")); }
    } else if (phase == 1) {
      bright = (c >= TAPE_C_MAX) ? bright + 1 : 0;
      if (bright >= 2) { phase = 2; passedAt = millis(); }
    } else if (millis() - passedAt >= (unsigned long)centerMs) {
      stopMotors();
      Serial.print(F("  칸 중앙 정지 (방향 오차 ")); Serial.print(angle - targetHeading, 1); Serial.println(F("도)"));
      return true;
    }

    if (millis() - lastIr > 50) {               // 50ms마다 앞 확인
      lastIr = millis();
      irHits = irBlocked() ? irHits + 1 : 0;
      if (irHits >= 2) { stopMotors(); Serial.println(F("  앞에 물체! 정지")); return false; }
    }
    if (millis() - t0 > 5000 * SLOW) {
      stopMotors();
      Serial.print(phase == 1 ? F("  테이프를 벗어나지 못함 (계속 어둡게 읽힘, 마지막 밝기 ")
                              : F("  5초 동안 테이프를 못 찾음 (마지막 밝기 "));
      Serial.print(c, 1); Serial.println(F(")"));
      return false;
    }
  }
}

// 목표 방향(targetHeading)까지 제자리 회전
void turnBy(float deg) {       // + 왼쪽, - 오른쪽
  targetHeading += deg;
  int dir = (deg < 0) ? +1 : -1;                // spin(+1) = 오른쪽(각도 감소)
  unsigned long t0 = millis();
  spin(dir);
  while (millis() - t0 < 5000) {
    updateAngle();
    float remain = (targetHeading - angle) * (deg < 0 ? -1 : 1);   // 남은 각도
    if (remain <= TURN_EARLY) break;
    delay(2);
  }
  stopMotors();
  unsigned long t1 = millis();
  while (millis() - t1 < 300) { updateAngle(); delay(2); }   // 관성으로 더 도는 것까지 측정
  Serial.print(F("  회전 완료 (목표와 차이 ")); Serial.print(angle - targetHeading, 1); Serial.println(F("도)"));
}

void runCommand(char c) {
  switch (c) {
    case 'f': Serial.println(F("[f] 앞으로 한 칸")); forwardOneTile(); break;
    case 'r': Serial.println(F("[r] 오른쪽 90도")); turnBy(-90); break;
    case 'l': Serial.println(F("[l] 왼쪽 90도"));   turnBy(+90); break;
    case 'u': Serial.println(F("[u] 뒤로 돌기"));   turnBy(-180); break;
    case '+': centerMs += 50; Serial.print(F("테이프 후 이동 시간 = ")); Serial.println(centerMs); break;
    case '-': centerMs = max(0, centerMs - 50); Serial.print(F("테이프 후 이동 시간 = ")); Serial.println(centerMs); break;
    case 's': streaming = !streaming; break;
    case 'g': calibrate(); break;
    default: return;
  }
  if (c == 'f' || c == 'r' || c == 'l' || c == 'u') delay(300);   // 동작 사이 잠깐 쉼
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_S2, OUTPUT); pinMode(PIN_S3, OUTPUT); pinMode(PIN_OUT, INPUT);
  pinMode(PIN_IR_LED, OUTPUT); pinMode(PIN_IR_RX, INPUT);
  servoL.attach(PIN_SERVO_L); servoR.attach(PIN_SERVO_R);
  stopMotors();
  if (!mpuInit()) { Serial.println(F("MPU6050 응답 없음! 배선 확인")); while (true) {} }
  calibrate();
  Serial.print(F("속도 ")); Serial.print(DRIVE_PCT); Serial.print(F("%, 테이프 후 이동 ")); Serial.print(centerMs); Serial.println(F("ms"));
  Serial.println(F("준비 완료. f / r / l / u / + / - / s / g  (예: ffrff)"));
}

void loop() {
  updateAngle();
  while (Serial.available()) runCommand(Serial.read());

  static unsigned long lastPrint = 0;
  if (streaming && millis() - lastPrint > 250) {
    lastPrint = millis();
    Serial.print(F("C:")); Serial.print(readClear(), 1);
    Serial.print(F("  각도:")); Serial.print(angle, 1);
    Serial.print(F("  목표:")); Serial.print(targetHeading, 0);
    Serial.print(F("  적외선:")); Serial.println(irBlocked() ? F("감지") : F("-"));
  }
  delay(2);
}
