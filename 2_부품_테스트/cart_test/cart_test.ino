/*
 * 카트 하드웨어 점검 코드 (블루투스 없이 USB로 테스트)
 * 시리얼 모니터: 9600bps, "새 줄" 설정. 아래 글자를 입력하고 Enter
 *
 *  [센서]
 *   s  : 센서값 계속 출력 켜기/끄기 (라인L/R, NEAR, 범퍼, 조도, 컬러, 자이로)
 *  [모터]
 *   f  : 앞으로 1초        b : 뒤로 1초
 *   l  : 제자리 왼쪽 1초   r : 제자리 오른쪽 1초
 *   x  : 정지
 *   1/2: 왼쪽 서보 정지값 -1/+1      3/4: 오른쪽 서보 정지값 -1/+1
 *  [자이로]
 *   g  : 자이로 영점 다시 잡기 (카트를 가만히 두고)
 *   t  : 자이로로 오른쪽 90도 회전    y : 왼쪽 90도 회전
 *  [효과]
 *   z  : 부저 + 상태 LED
 */
#include <Servo.h>
#include <Wire.h>

// ===== 핀 (카트 핀 맵) =====
const int PIN_BUMP = 2, PIN_NEAR = 3, PIN_BUZZER = 4;
// 서보는 BOE 쉴드 서보 헤더 D12, D13 (왼쪽/오른쪽이 반대면 두 숫자를 바꾸기)
const int PIN_SERVO_L = 13, PIN_SERVO_R = 12, PIN_LED = 7;
// 라인센서는 비어 있는 D5, D6으로 이동
const int PIN_LINE_L = 5, PIN_LINE_R = 6;
const int PIN_CDS = A0, PIN_S2 = A1, PIN_S3 = A2, PIN_COLOR_OUT = A3;

// ===== 서보 =====
int stopL = 1500, stopR = 1500;   // 정지 펄스(µs). 1/2/3/4 키로 5씩 조정 후 메모
int speedUs = 100;            // 정지값 기준 ±µs (50~200, 클수록 빠름)
// 서보가 좌우 반대로 달려 있어서 "앞으로"는 왼쪽 +, 오른쪽 - 방향
// 앞으로 버튼(f)을 눌렀는데 뒤로 가면 아래 두 값의 부호를 바꾸세요
const int DIR_L = +1, DIR_R = -1;   // 카트 A 확인: 왼쪽(13) +방향=앞, 오른쪽(12) +방향=뒤

Servo servoL, servoR;

// ===== 자이로 (MPU6050) =====
const int MPU = 0x68;
float gyroBiasZ = 0;
bool mpuOk = false;

bool streaming = false;

// ---------------------------------------------------------------
void drive(int l, int r) {          // l, r: -100~100 (앞으로 +)
  servoL.writeMicroseconds(stopL + DIR_L * l * speedUs / 100);
  servoR.writeMicroseconds(stopR + DIR_R * r * speedUs / 100);
}
void stopMotors() { servoL.writeMicroseconds(stopL); servoR.writeMicroseconds(stopR); }

// ---------------------------------------------------------------
bool mpuInit() {
  Wire.begin();
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0);  // 절전 해제
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU);
  Wire.write(0x1B); Wire.write(0);  // 자이로 ±250°/s
  Wire.endTransmission();
  return true;
}

float gyroZraw() {                  // °/s
  Wire.beginTransmission(MPU);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  if (Wire.available() < 2) return 0;
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v / 131.0;
}

void gyroCalibrate() {
  Serial.println(F("자이로 영점 잡는 중... 카트를 움직이지 마세요"));
  float sum = 0;
  for (int i = 0; i < 300; i++) { sum += gyroZraw(); delay(3); }
  gyroBiasZ = sum / 300;
  Serial.print(F("영점 = ")); Serial.println(gyroBiasZ, 3);
}

// 자이로로 각도를 적분하면서 회전 (dir: +1 오른쪽, -1 왼쪽)
void turn90(int dir) {
  if (!mpuOk) { Serial.println(F("MPU6050 없음")); return; }
  float angle = 0;
  unsigned long last = micros(), start = millis();
  drive(dir * 60, -dir * 60);
  while (abs(angle) < 85 && millis() - start < 4000) {   // 관성 때문에 5도 일찍 멈춤
    unsigned long now = micros();
    float dt = (now - last) / 1e6;
    last = now;
    angle += (gyroZraw() - gyroBiasZ) * dt;
    delay(2);
  }
  stopMotors();
  delay(300);
  // 멈춘 뒤 관성으로 더 돈 각도까지 측정
  for (int i = 0; i < 100; i++) {
    unsigned long now = micros();
    angle += (gyroZraw() - gyroBiasZ) * (now - last) / 1e6;
    last = now;
    delay(3);
  }
  Serial.print(F("회전 각도: ")); Serial.print(abs(angle), 1);
  Serial.println(F("도 (90에 가까울수록 좋음)"));
}

// ---------------------------------------------------------------
float readColor(bool s2, bool s3) {
  digitalWrite(PIN_S2, s2); digitalWrite(PIN_S3, s3);
  delay(2);
  unsigned long p = pulseIn(PIN_COLOR_OUT, LOW, 40000);
  return p ? 100000.0 / p : 0;
}

void printSensors() {
  Serial.print(F("라인L:")); Serial.print(digitalRead(PIN_LINE_L));
  Serial.print(F(" R:"));    Serial.print(digitalRead(PIN_LINE_R));
  Serial.print(F(" | NEAR:")); Serial.print(digitalRead(PIN_NEAR));
  Serial.print(F(" 범퍼:"));   Serial.print(digitalRead(PIN_BUMP));
  Serial.print(F(" | 조도:")); Serial.print(analogRead(PIN_CDS));
  Serial.print(F(" | R:")); Serial.print(readColor(LOW, LOW), 0);
  Serial.print(F(" G:"));   Serial.print(readColor(HIGH, HIGH), 0);
  Serial.print(F(" B:"));   Serial.print(readColor(LOW, HIGH), 0);
  Serial.print(F(" C:"));   Serial.print(readColor(HIGH, LOW), 0);
  if (mpuOk) { Serial.print(F(" | 자이로Z:")); Serial.print(gyroZraw() - gyroBiasZ, 1); }
  Serial.println();
}

void printStop() {
  Serial.print(F("정지값  L=")); Serial.print(stopL);
  Serial.print(F("  R=")); Serial.println(stopR);
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(9600);
  pinMode(PIN_BUMP, INPUT_PULLUP);
  pinMode(PIN_NEAR, INPUT_PULLUP);
  pinMode(PIN_LINE_L, INPUT);
  pinMode(PIN_LINE_R, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_S2, OUTPUT);
  pinMode(PIN_S3, OUTPUT);
  pinMode(PIN_COLOR_OUT, INPUT);

  servoL.attach(PIN_SERVO_L);
  servoR.attach(PIN_SERVO_R);
  stopMotors();

  mpuOk = mpuInit();
  Serial.println(mpuOk ? F("MPU6050 연결됨") : F("MPU6050 응답 없음 (A4/A5 배선 확인)"));
  if (mpuOk) gyroCalibrate();

  Serial.println(F("준비 완료. s/f/b/l/r/x/1~4/g/t/y/z 입력"));
  printStop();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': streaming = !streaming; break;
      case 'f': drive(100, 100);  delay(1000); stopMotors(); break;
      case 'b': drive(-100, -100); delay(1000); stopMotors(); break;
      case 'l': drive(-60, 60);   delay(1000); stopMotors(); break;
      case 'r': drive(60, -60);   delay(1000); stopMotors(); break;
      case 'x': stopMotors(); break;
      case '1': stopL -= 5; stopMotors(); printStop(); break;
      case '2': stopL += 5; stopMotors(); printStop(); break;
      case '3': stopR -= 5; stopMotors(); printStop(); break;
      case '4': stopR += 5; stopMotors(); printStop(); break;
      case 'g': stopMotors(); gyroCalibrate(); break;
      case 't': turn90(+1); break;
      case 'y': turn90(-1); break;
      case 'z':
        digitalWrite(PIN_LED, HIGH);
        tone(PIN_BUZZER, 1500, 300); delay(400);
        tone(PIN_BUZZER, 2000, 300); delay(400);
        digitalWrite(PIN_LED, LOW);
        break;
    }
  }
  if (streaming) { printSensors(); delay(250); }
}
