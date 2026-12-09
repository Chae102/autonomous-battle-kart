/*
 * 컬러센서(TCS3200) 테이프 감지 + 타일 감지 테스트
 *
 * [연결] S0=5V, S1=GND, OE=GND, S2=A1, S3=A2, OUT=A3, LED 핀 = D8 (GND에서 옮기기)
 * 시리얼 모니터: 9600bps, "새 줄"
 *
 *  s : 값 계속 보기 켜기/끄기
 *      [LED 켬]  C 밝기 → 테이프 감지용 (테이프 = 어둡게, 바닥 = 밝게)
 *      [LED 끔]  C 밝기 → 타일 켜짐 확인용 (바닥 LED 빛만)
 *  f : 앞으로 천천히 가면서 테이프를 지나갈 때 값 기록 (3초)
 */
#include <Servo.h>

const int PIN_S2 = A1, PIN_S3 = A2, PIN_OUT = A3;
const int PIN_COLOR_LED = 8;
const bool LED_ON_LEVEL = HIGH;      // LED 핀을 HIGH로 했을 때 켜지면 HIGH (반대면 LOW)

// 카트 설정 (A, B 동일)
const int PIN_SERVO_L = 13, PIN_SERVO_R = 12;
const int DIR_L = +1, DIR_R = -1;
int stopL = 1500, stopR = 1500;
int slowUs = 50;                     // 테이프 지나갈 때 속도

Servo servoL, servoR;
bool streaming = false;

void colorLed(bool on) { digitalWrite(PIN_COLOR_LED, on ? LED_ON_LEVEL : !LED_ON_LEVEL); }

// Clear 채널 밝기 (클수록 밝음)
float readClear() {
  digitalWrite(PIN_S2, HIGH); digitalWrite(PIN_S3, LOW);
  unsigned long p = pulseIn(PIN_OUT, LOW, 20000);
  return p ? 10000.0 / p : 0;
}

float avgClear(int n) {
  float s = 0;
  for (int i = 0; i < n; i++) s += readClear();
  return s / n;
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_S2, OUTPUT); pinMode(PIN_S3, OUTPUT); pinMode(PIN_OUT, INPUT);
  pinMode(PIN_COLOR_LED, OUTPUT);
  servoL.attach(PIN_SERVO_L); servoR.attach(PIN_SERVO_R);
  servoL.writeMicroseconds(stopL); servoR.writeMicroseconds(stopR);
  Serial.println(F("컬러센서 테스트. s = 값 보기, f = 천천히 가며 테이프 기록"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') streaming = !streaming;
    if (c == 'f') {
      Serial.println(F("[f] LED 켜고 천천히 전진하며 기록 (시간ms, 밝기)"));
      colorLed(true);
      delay(20);
      servoL.writeMicroseconds(stopL + DIR_L * slowUs);
      servoR.writeMicroseconds(stopR + DIR_R * slowUs);
      unsigned long t0 = millis();
      while (millis() - t0 < 3000) {
        Serial.print(millis() - t0); Serial.print(F(", "));
        Serial.println(avgClear(2), 1);
      }
      servoL.writeMicroseconds(stopL); servoR.writeMicroseconds(stopR);
      Serial.println(F("[f] 끝. 테이프를 지날 때 숫자가 확 떨어졌는지 보세요"));
    }
  }

  if (streaming) {
    // 이 보드는 LED 핀이 없어서 흰색 LED가 항상 켜져 있음 → C, R, G, B를 모두 출력
    float c = avgClear(5);
    digitalWrite(PIN_S2, LOW);  digitalWrite(PIN_S3, LOW);   // Red
    unsigned long pr = pulseIn(PIN_OUT, LOW, 20000);
    digitalWrite(PIN_S2, HIGH); digitalWrite(PIN_S3, HIGH);  // Green
    unsigned long pg = pulseIn(PIN_OUT, LOW, 20000);
    digitalWrite(PIN_S2, LOW);  digitalWrite(PIN_S3, HIGH);  // Blue
    unsigned long pb = pulseIn(PIN_OUT, LOW, 20000);
    Serial.print(F("C:")); Serial.print(c, 1);
    Serial.print(F("  R:")); Serial.print(pr ? 10000.0 / pr : 0, 1);
    Serial.print(F("  G:")); Serial.print(pg ? 10000.0 / pg : 0, 1);
    Serial.print(F("  B:")); Serial.println(pb ? 10000.0 / pb : 0, 1);
    delay(200);
  }
}
