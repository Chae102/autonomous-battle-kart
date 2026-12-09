/*
 * 자이로(MPU6050) 테스트
 * 시리얼 모니터: 9600bps, "새 줄"
 *
 *  s : 현재 회전 속도와 누적 각도 계속 보기 켜기/끄기
 *  0 : 누적 각도 0으로
 *  g : 영점 다시 잡기 (카트를 가만히 두고)
 *  t : 오른쪽 90도 회전      y : 왼쪽 90도 회전
 *  +/- : 회전을 멈추는 각도 조정 (관성 보정, 1도 단위)
 *  [ / ] : 회전 속도 줄이기 / 늘리기
 */
#include <Wire.h>
#include <Servo.h>

// ===== 카트 A 설정 =====
const int PIN_SERVO_L = 13, PIN_SERVO_R = 12;
const int DIR_L = +1, DIR_R = -1;
int stopL = 1500, stopR = 1500;
int turnUs = 60;            // 회전 속도 (정지값 기준 ±µs)
int stopAngle = 85;         // 이 각도에서 모터를 멈춤 (관성으로 조금 더 돌아서 90에 맞추기)
const int GYRO_SIGN = -1;     // 카트 A 확인: -1 (손으로 왼쪽으로 돌렸을 때 각도가 + 가 되도록)

const int MPU = 0x68;
Servo servoL, servoR;
float biasZ = 0;
float angle = 0;            // 누적 각도 (왼쪽 +, 오른쪽 -)
unsigned long lastUs = 0;
bool mpuOk = false, streaming = false;

// ---------------------------------------------------------------
void drive(int l, int r) {   // -100~100
  servoL.writeMicroseconds(stopL + DIR_L * turnUs * l / 100);
  servoR.writeMicroseconds(stopR + DIR_R * turnUs * r / 100);
}
void stopMotors() { servoL.writeMicroseconds(stopL); servoR.writeMicroseconds(stopR); }

bool mpuInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);      // 배선 문제로 멈추지 않게
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0);      // 절전 해제
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU);
  Wire.write(0x1A); Wire.write(3);      // 저역 필터 (진동 줄이기)
  Wire.endTransmission();
  Wire.beginTransmission(MPU);
  Wire.write(0x1B); Wire.write(0);      // ±250°/s
  Wire.endTransmission();
  return true;
}

float rawZ() {                          // °/s
  Wire.beginTransmission(MPU);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  if (Wire.available() < 2) return 0;
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v / 131.0;
}

void calibrate() {
  stopMotors();
  Serial.println(F("영점 잡는 중... 카트를 움직이지 마세요 (2초)"));
  delay(500);
  float sum = 0;
  for (int i = 0; i < 500; i++) { sum += rawZ(); delay(3); }
  biasZ = sum / 500;
  angle = 0;
  lastUs = micros();
  Serial.print(F("영점 = ")); Serial.print(biasZ, 3); Serial.println(F(" °/s"));
}

// 각도 적분 (loop에서 계속 호출)
float updateAngle() {
  unsigned long now = micros();
  float dt = (now - lastUs) / 1e6;
  lastUs = now;
  float rate = GYRO_SIGN * (rawZ() - biasZ);
  if (abs(rate) < 0.3) rate = 0;        // 아주 작은 흔들림은 무시 (가만히 있을 때 각도가 흐르는 것 방지)
  angle += rate * dt;
  return rate;
}

void turn(int dir) {                    // dir: +1 오른쪽, -1 왼쪽
  float start = angle;
  unsigned long t0 = millis();
  drive(dir * 100, -dir * 100);
  while (abs(angle - start) < stopAngle && millis() - t0 < 4000) {
    updateAngle();
    delay(2);
  }
  stopMotors();
  unsigned long t1 = millis();          // 멈춘 뒤 관성으로 더 도는 것까지 측정
  while (millis() - t1 < 400) { updateAngle(); delay(2); }
  float turned = abs(angle - start);
  Serial.print(dir > 0 ? F("오른쪽") : F("왼쪽"));
  Serial.print(F(" 회전: ")); Serial.print(turned, 1);
  Serial.print(F("도  (멈춤 각도 ")); Serial.print(stopAngle);
  Serial.print(F(", 속도 ")); Serial.print(turnUs); Serial.println(F(")"));
  if (turned > 93)      Serial.println(F("  → 너무 많이 돎: - 입력 (또는 [ 로 속도 줄이기)"));
  else if (turned < 87) Serial.println(F("  → 덜 돎: + 입력"));
  else                  Serial.println(F("  → 좋아요!"));
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(9600);
  servoL.attach(PIN_SERVO_L);
  servoR.attach(PIN_SERVO_R);
  stopMotors();

  mpuOk = mpuInit();
  if (!mpuOk) {
    Serial.println(F("MPU6050 응답 없음! VCC-5V, GND, SDA-A4, SCL-A5 확인"));
    return;
  }
  Serial.println(F("MPU6050 연결됨"));
  calibrate();
  Serial.println(F("명령: s / 0 / g / t / y / + / - / [ / ]"));
}

void loop() {
  if (!mpuOk) return;
  float rate = updateAngle();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': streaming = !streaming; break;
      case '0': angle = 0; Serial.println(F("각도 0")); break;
      case 'g': calibrate(); break;
      case 't': turn(+1); break;
      case 'y': turn(-1); break;
      case '+': stopAngle++; Serial.print(F("멈춤 각도 = ")); Serial.println(stopAngle); break;
      case '-': stopAngle--; Serial.print(F("멈춤 각도 = ")); Serial.println(stopAngle); break;
      case '[': turnUs = max(20, turnUs - 10); Serial.print(F("회전 속도 = ")); Serial.println(turnUs); break;
      case ']': turnUs = min(200, turnUs + 10); Serial.print(F("회전 속도 = ")); Serial.println(turnUs); break;
    }
  }

  static unsigned long lastPrint = 0;
  if (streaming && millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.print(F("회전속도: ")); Serial.print(rate, 1);
    Serial.print(F(" °/s   누적 각도: ")); Serial.println(angle, 1);
  }
  delay(2);
}
