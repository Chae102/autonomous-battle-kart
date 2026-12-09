/*
 * 조도 센서(CDS) 테스트 - 터널 감지
 * 시리얼 모니터: 9600bps, "새 줄"
 *
 *  자동으로 0.2초마다 값 출력
 *  b : 지금 값을 "밝을 때" 기준으로 저장 (평소 바닥 위에서)
 *  d : 지금 값을 "어두울 때" 기준으로 저장 (터널 안 또는 손으로 가렸을 때)
 *  두 기준이 저장되면 중간값으로 밝음/어두움(터널)을 판정하고,
 *  터널에 들어가는 순간 부저가 울려요.
 */

const int PIN_CDS    = A0;
const int PIN_BUZZER = 4;

int brightRef = -1, darkRef = -1;
bool inTunnel = false;

int readCds() {                    // 10번 평균 (흔들림 줄이기)
  long sum = 0;
  for (int i = 0; i < 10; i++) { sum += analogRead(PIN_CDS); delay(2); }
  return sum / 10;
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_BUZZER, OUTPUT);
  Serial.println(F("조도 센서 테스트"));
  Serial.println(F("평소 바닥에서 b, 터널 안(또는 손으로 가림)에서 d 입력"));
}

void loop() {
  int v = readCds();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'b') { brightRef = v; Serial.print(F("*** 밝을 때 기준 = ")); Serial.println(v); }
    if (c == 'd') { darkRef = v;   Serial.print(F("*** 어두울 때 기준 = ")); Serial.println(v); }
  }

  Serial.print(F("조도 값: ")); Serial.print(v);

  if (brightRef >= 0 && darkRef >= 0) {
    int threshold = (brightRef + darkRef) / 2;
    // 배선에 따라 어두울 때 값이 작아질 수도, 커질 수도 있어서 두 경우 모두 처리
    bool dark = (darkRef < brightRef) ? (v < threshold) : (v > threshold);

    Serial.print(F("   기준 ")); Serial.print(threshold);
    Serial.print(dark ? F("   → 어두움 (터널)") : F("   → 밝음"));

    if (dark && !inTunnel) tone(PIN_BUZZER, 800, 200);    // 터널 진입 경고음
    inTunnel = dark;

    if (abs(brightRef - darkRef) < 50)
      Serial.print(F("   (차이가 작아요: 저항·위치 확인)"));
  }
  Serial.println();
  delay(200);
}
