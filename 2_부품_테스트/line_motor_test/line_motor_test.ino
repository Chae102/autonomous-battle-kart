/*
 * 라인센서 + 모터 테스트
 * 시리얼 모니터: 9600bps, "새 줄"
 *
 *  s   : 라인센서 값 계속 보기 켜기/끄기
 *  f/b : 앞/뒤 1초      l/r : 제자리 왼쪽/오른쪽 1초      x : 정지
 *  1/2 : 왼쪽 정지값 -/+   3/4 : 오른쪽 정지값 -/+
 *  a   : 검은 선까지 직진 → 양쪽 센서로 각도 맞추기 → 칸 중앙까지 더 가서 정지
 *  +/- : a 동작에서 선을 지난 뒤 더 가는 시간 늘리기/줄이기 (50ms 단위)
 */
#include <Servo.h>

// ===== 핀 =====
const int PIN_SERVO_L = 13;     // 좌우가 반대면 12와 13을 바꾸기
const int PIN_SERVO_R = 12;
const int PIN_LINE_L  = 5;      // BFD-1000 S1
const int PIN_LINE_R  = 6;      // BFD-1000 S5

// ===== 설정 =====
int stopL = 1500, stopR = 1500;  // 정지 펄스(µs). 1~4 키로 5씩 조정
const int DIR_L = +1, DIR_R = -1;   // 카트 A 확인: 왼쪽(13) +방향=앞, 오른쪽(12) +방향=뒤
int speedUs = 80;               // 정지값 기준 ±µs (작을수록 느리고 정확)
const int LINE_BLACK = 0;       // 확인 결과: 반사(흰색)=1, 검정/허공=0
int centerMs = 400;             // 선을 지난 뒤 칸 중앙까지 더 가는 시간

Servo servoL, servoR;
bool streaming = false;

void drive(int l, int r) {      // -100 ~ 100 (앞으로 +)
  servoL.writeMicroseconds(stopL + DIR_L * l * speedUs / 100);
  servoR.writeMicroseconds(stopR + DIR_R * r * speedUs / 100);
}
void stopMotors() { servoL.writeMicroseconds(stopL); servoR.writeMicroseconds(stopR); }

bool blackL() { return digitalRead(PIN_LINE_L) == LINE_BLACK; }
bool blackR() { return digitalRead(PIN_LINE_R) == LINE_BLACK; }

void printLine() {
  Serial.print(F("라인 L:")); Serial.print(digitalRead(PIN_LINE_L));
  Serial.print(blackL() ? F("(검정)") : F("(바닥)"));
  Serial.print(F("  R:")); Serial.print(digitalRead(PIN_LINE_R));
  Serial.println(blackR() ? F("(검정)") : F("(바닥)"));
}

void printSettings() {
  Serial.print(F("정지값 L=")); Serial.print(stopL);
  Serial.print(F(" R=")); Serial.print(stopR);
  Serial.print(F("  중앙까지 시간=")); Serial.print(centerMs); Serial.println(F("ms"));
}

// 검은 선까지 가서 각도를 맞추고, 칸 중앙에서 멈추기
void alignAndCenter() {
  Serial.println(F("[a] 선 찾는 중..."));
  unsigned long start = millis();
  bool doneL = false, doneR = false;
  drive(100, 100);
  // 먼저 닿은 쪽 바퀴는 멈추고, 반대쪽만 계속 가서 차체를 선과 평행하게 맞춤
  while (!(doneL && doneR)) {
    if (!doneL && blackL()) doneL = true;
    if (!doneR && blackR()) doneR = true;
    drive(doneL ? 0 : 100, doneR ? 0 : 100);
    if (millis() - start > 5000) {
      stopMotors();
      Serial.println(F("[a] 5초 안에 선을 못 찾음. 라인센서 값/LINE_BLACK 확인"));
      return;
    }
  }
  stopMotors();
  Serial.print(F("[a] 선 도착 ("));
  Serial.print(millis() - start); Serial.println(F("ms). 각도 맞춤 완료"));
  delay(200);

  // 선을 벗어날 때까지 직진 후, 정해진 시간만큼 더 가서 칸 중앙에 정지
  drive(100, 100);
  while (blackL() || blackR()) delay(1);
  delay(centerMs);
  stopMotors();
  Serial.println(F("[a] 정지. 카트가 칸 중앙에 섰는지 확인하세요"));
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_LINE_L, INPUT);
  pinMode(PIN_LINE_R, INPUT);
  servoL.attach(PIN_SERVO_L);
  servoR.attach(PIN_SERVO_R);
  stopMotors();
  Serial.println(F("라인센서 + 모터 테스트. s/f/b/l/r/x/1~4/a/+/- 입력"));
  printSettings();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': streaming = !streaming; break;
      case 'f': drive(100, 100);   delay(1000); stopMotors(); break;
      case 'b': drive(-100, -100); delay(1000); stopMotors(); break;
      case 'l': drive(-100, 100);  delay(1000); stopMotors(); break;
      case 'r': drive(100, -100);  delay(1000); stopMotors(); break;
      case 'x': stopMotors(); break;
      case '1': stopL -= 5; stopMotors(); printSettings(); break;
      case '2': stopL += 5; stopMotors(); printSettings(); break;
      case '3': stopR -= 5; stopMotors(); printSettings(); break;
      case '4': stopR += 5; stopMotors(); printSettings(); break;
      case 'a': alignAndCenter(); break;
      case '+': centerMs += 50; printSettings(); break;
      case '-': centerMs = max(0, centerMs - 50); printSettings(); break;
    }
  }
  if (streaming) { printLine(); delay(200); }
}
