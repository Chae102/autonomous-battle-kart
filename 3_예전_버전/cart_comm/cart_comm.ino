/*
 * 카트 통신 펌웨어 (카트 A / B 공통)
 * - HC-06 블루투스로 라즈베리파이 서버와 통신
 * - 적외선 송신(D9, 38kHz) + 수신(D3)으로 앞 물체 감지 → 즉시 정지 + "ATK" 송신
 * - D2(범퍼, 선택) 충돌 → "BUMP" 송신
 * - 서버 "HIT" 수신 → 스턴 (부저 + 제자리 회전 + LED 빠른 깜빡임)
 *
 * 카트 B에 올릴 때는 CART_ID 만 'B'로 바꾸세요.
 *
 * [테스트 방법]
 * PC에 USB로 연결한 채 시리얼 모니터(9600, "새 줄" 설정)에서
 *   POS,2,3,N   → 서버로 "A,POS,2,3,N" 전송
 *   TILE,2,3    → 서버로 "A,TILE,2,3" 전송
 * 처럼 입력하면 서버와 통신을 확인할 수 있어요.
 */
#include <SoftwareSerial.h>
#include <Servo.h>

// ===== 카트 설정 =====
const char CART_ID = 'A';            // 카트 B는 'B'

// ===== 핀 맵 =====
const int PIN_BUMP    = 2;           // 범퍼 스위치 (선택, INT0)
const int PIN_IR_RX   = 3;           // 적외선 수신기 OUT
const int PIN_BUZZER  = 4;
const int PIN_SERVO_L = 13;          // BOE 쉴드 서보 헤더 (왼쪽)
const int PIN_SERVO_R = 12;          // 오른쪽
const int PIN_LED     = 7;
const int PIN_IR_LED  = 9;           // 적외선 송신 LED (4.7kΩ 직렬)
const int PIN_BT_RX   = 10;          // HC-06 TXD
const int PIN_BT_TX   = 11;          // HC-06 RXD (1k+2k 분압)

// ===== 보정값 =====
const int  SERVO_STOP_L    = 1500;   // 서보 정지 펄스(µs) - 테스트로 찾은 값
const int  SERVO_STOP_R    = 1500;
const int  DIR_L = +1, DIR_R = -1;   // 카트 A 확인: 왼쪽(13) +가 앞, 오른쪽(12) +가 뒤
const int  DRIVE_US        = 100;    // 주행 속도 (정지값 기준 ±µs)
const int  SPIN_SPEED      = 100;    // 스턴 회전 속도 (정지값 기준 ±µs)
const unsigned int IR_FREQ = 38000;  // 적외선 송신 주파수 (감지 거리 조절용)
const unsigned long IR_CHECK_MS = 50;  // 앞 물체 확인 주기
const byte IR_HITS_NEEDED  = 2;      // 연속 몇 번 감지되면 진짜로 판단 (오감지 방지)

// ===== 타이밍 =====
const unsigned long STUN_MS        = 2000;  // 스턴 지속 시간
const unsigned long ATK_COOLDOWN   = 800;   // 공격 연속 송신 방지
const unsigned long BUMP_COOLDOWN  = 300;
const unsigned long LINK_TIMEOUT   = 8000;  // 이 시간 동안 수신이 없으면 연결 끊김으로 표시

SoftwareSerial bt(PIN_BT_RX, PIN_BT_TX);
Servo servoL, servoR;

volatile bool bumpFlag = false;
bool frontBlocked = false;            // 지금 앞에 물체가 있는지
byte irHits = 0;
unsigned long lastIrCheck = 0;
unsigned long buzzerBusyUntil = 0;    // 부저가 울리는 동안은 적외선 감지를 쉼 (tone 타이머 공유)
volatile bool motorsLocked = false;   // true면 주행 코드가 모터를 움직이지 않음

char btBuf[32];  byte btLen = 0;
char pcBuf[32];  byte pcLen = 0;

unsigned long lastRxMs   = 0;
unsigned long stunUntil  = 0;
unsigned long lastAtkMs  = 0;
unsigned long lastBumpMs = 0;
volatile bool stunned = false;

int scoreA = 0, scoreB = 0;

// ---------------------------------------------------------------
// 범퍼 인터럽트: 충돌 즉시 모터 정지
// ---------------------------------------------------------------
void isrBump() {
  if (!stunned) {
    servoL.writeMicroseconds(SERVO_STOP_L);
    servoR.writeMicroseconds(SERVO_STOP_R);
  }
  motorsLocked = true;
  bumpFlag = true;
}

// ---------------------------------------------------------------
// 송신
// ---------------------------------------------------------------
void sendMsg(const char* body) {
  bt.print(CART_ID);
  bt.print(',');
  bt.print(body);
  bt.print('\n');
  Serial.print(F("[TX] ")); Serial.print(CART_ID); Serial.print(','); Serial.println(body);
}

// 주행 로직에서 호출: 칸 중앙에 도착했을 때
void reportPosition(int x, int y, char heading) {
  char msg[20];
  snprintf(msg, sizeof(msg), "POS,%d,%d,%c", x, y, heading);
  sendMsg(msg);
}

// 주행 로직에서 호출: 컬러센서로 켜진 타일을 확인했을 때
void claimTile(int x, int y) {
  char msg[20];
  snprintf(msg, sizeof(msg), "TILE,%d,%d", x, y);
  sendMsg(msg);
}

// ---------------------------------------------------------------
// 모터 / 효과
// ---------------------------------------------------------------
void stopMotors() {
  servoL.writeMicroseconds(SERVO_STOP_L);
  servoR.writeMicroseconds(SERVO_STOP_R);
}

// 주행 코드는 반드시 이 함수를 통해 모터를 움직이세요 (스턴/감지 중 무시됨)
void driveMotors(int left, int right) {   // -100 ~ 100 (앞으로 +)
  if (motorsLocked || stunned) return;
  servoL.writeMicroseconds(SERVO_STOP_L + DIR_L * DRIVE_US * left / 100);
  servoR.writeMicroseconds(SERVO_STOP_R + DIR_R * DRIVE_US * right / 100);
}

void beep(int freq, int ms) {
  tone(PIN_BUZZER, freq, ms);   // 비차단 방식
  buzzerBusyUntil = millis() + ms + 5;
}

// 적외선 헤드라이트: 38kHz로 잠깐 쏘고 반사가 오는지 확인
bool irDetect() {
  tone(PIN_IR_LED, IR_FREQ, 8);
  delay(1);
  bool hit = (digitalRead(PIN_IR_RX) == LOW);   // 반사를 받으면 LOW
  delay(1);
  return hit;
}

// 주기적으로 앞을 확인. 새로 물체가 나타나면 정지 + ATK
void checkFront() {
  unsigned long now = millis();
  if (now - lastIrCheck < IR_CHECK_MS) return;
  if (stunned || (long)(now - buzzerBusyUntil) < 0) return;   // 부저와 타이머가 겹치는 동안은 쉼
  lastIrCheck = now;

  if (irDetect()) {
    if (irHits < IR_HITS_NEEDED) irHits++;
  } else {
    irHits = 0;
  }

  bool blocked = (irHits >= IR_HITS_NEEDED);
  if (blocked && !frontBlocked) {               // 앞에 물체가 새로 나타남
    stopMotors();
    motorsLocked = true;                        // 서버가 RESUME을 보낼 때까지 정지
    if (now - lastAtkMs > ATK_COOLDOWN) {
      lastAtkMs = now;
      sendMsg("ATK");
    }
  }
  frontBlocked = blocked;
}

void startStun(unsigned long ms) {
  stunned = true;
  stunUntil = millis() + ms;
  // 왼쪽(13)은 +가 앞, 오른쪽(12)은 +가 뒤 → 둘 다 +를 주면 제자리 회전
  servoL.writeMicroseconds(SERVO_STOP_L + SPIN_SPEED);
  servoR.writeMicroseconds(SERVO_STOP_R + SPIN_SPEED);
  tone(PIN_BUZZER, 1200);
  irHits = 0;
  frontBlocked = false;
  Serial.println(F("[STUN] 시작"));
}

void updateStun() {
  if (stunned && (long)(millis() - stunUntil) >= 0) {
    stunned = false;
    noTone(PIN_BUZZER);
    stopMotors();
    sendMsg("RECOVER");
    Serial.println(F("[STUN] 종료"));
  }
}

// 상태 LED: 연결됨=켜짐 / 끊김=느린 깜빡임 / 스턴=빠른 깜빡임
void updateStatusLed() {
  unsigned long now = millis();
  bool linked = (lastRxMs != 0) && (now - lastRxMs < LINK_TIMEOUT);
  bool on;
  if (stunned)      on = (now / 100) % 2;
  else if (linked)  on = true;
  else              on = (now / 500) % 2;
  digitalWrite(PIN_LED, on);
}

// ---------------------------------------------------------------
// 서버 명령 처리
// ---------------------------------------------------------------
void handleCommand(char* cmd) {
  Serial.print(F("[RX] ")); Serial.println(cmd);
  lastRxMs = millis();

  if (strcmp(cmd, "PING") == 0) {
    sendMsg("PONG");
  }
  else if (strcmp(cmd, "WELCOME") == 0) {
    beep(1800, 80);
  }
  else if (strncmp(cmd, "HIT", 3) == 0) {
    // "HIT" 또는 "HIT,4000" (스턴 시간 ms, 터널 킬존이면 길어짐)
    unsigned long ms = STUN_MS;
    if (cmd[3] == ',') ms = strtoul(cmd + 4, NULL, 10);
    startStun(ms);
  }
  else if (strncmp(cmd, "OK,TILE", 7) == 0) {
    beep(2000, 120);                 // 득점 알림
  }
  else if (strcmp(cmd, "NO,TILE") == 0) {
    beep(400, 120);
  }
  else if (strcmp(cmd, "OK,ATK") == 0) {
    beep(2500, 60);                  // 공격 성공
  }
  else if (strncmp(cmd, "SCORE,", 6) == 0) {
    sscanf(cmd + 6, "%d,%d", &scoreA, &scoreB);
  }
  else if (strcmp(cmd, "RESET") == 0) {
    beep(1000, 300);                 // 맵 리셋
  }
  else if (strcmp(cmd, "RESUME") == 0) {
    motorsLocked = false;            // 서버가 주행 재개 허용
  }
  else if (strcmp(cmd, "STOP") == 0) {
    motorsLocked = true;
    stopMotors();
  }
  // TODO: MOVE,F / MOVE,L / MOVE,R 등 수동 조작 명령을 여기에 추가
}

// 줄 단위 비차단 수신
void readLine(Stream& s, char* buf, byte& len, bool fromPc) {
  while (s.available()) {
    char c = s.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      if (len > 0) {
        if (fromPc) sendMsg(buf);    // PC 입력은 서버로 전달 (테스트용)
        else        handleCommand(buf);
      }
      len = 0;
    } else if (len < 31) {
      buf[len++] = c;
    }
  }
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(9600);
  bt.begin(9600);

  pinMode(PIN_BUMP, INPUT_PULLUP);
  pinMode(PIN_IR_RX, INPUT);
  pinMode(PIN_IR_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  servoL.attach(PIN_SERVO_L);
  servoR.attach(PIN_SERVO_R);
  stopMotors();

  attachInterrupt(digitalPinToInterrupt(PIN_BUMP), isrBump, FALLING);

  delay(500);
  sendMsg("HELLO");
}

void loop() {
  readLine(bt, btBuf, btLen, false);
  readLine(Serial, pcBuf, pcLen, true);

  unsigned long now = millis();

  checkFront();

  if (bumpFlag) {
    bumpFlag = false;
    if (now - lastBumpMs > BUMP_COOLDOWN) {
      lastBumpMs = now;
      sendMsg("BUMP");
    }
  }

  updateStun();
  updateStatusLed();

  // TODO: 주행 / 라인 정렬 / 컬러센서 로직
  //  - 모터는 driveMotors(left, right) 로만 움직이기 (-100~100, 앞으로 +)
  //  - 칸 중앙 도착 시 reportPosition(x, y, 'N');
  //  - 켜진 타일이면 claimTile(x, y);
  //  - 감지 후 재출발할 때는 motorsLocked = false; 로 해제
}
