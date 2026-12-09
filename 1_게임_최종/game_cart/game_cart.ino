/*
 * ================================================================
 *  게임용 카트 펌웨어 (카트 A / B 공통) - 통합본
 * ================================================================
 *  - 서버에서 맵(MAP), 꺼진 칸(OFF), 상대 위치(OPP)를 받아 기억
 *  - 이동: 앞뒤좌우 네 칸 중 점수가 가장 높은 칸으로. 네 칸이 모두 꺼져 있으면 가장 가까운 점수 칸을 찾아감
 *  - 칸 획득: 새 칸에 도착해서 POS를 보내면 서버가 자동으로 점수 + LED 끄기 (지나간 칸은 모두 획득)
 *  - 공격: 서버 좌표로 판정. 상대가 직선 2칸 안에 있으면 그쪽으로 돌아서 ATK
 *  - 적외선: 장애물 피하기 전용
 *      · 칸 중앙에서 출발 전에 앞이 막혀 있으면 → 그 방향은 잠시 빼고 다른 칸으로
 *      · 가는 도중 앞에 물체가 나타나면 → 잠깐 멈춰 기다렸다가 비키면 다음 칸 중앙까지 이동
 *  - 후진 없음. 이동은 항상 칸 중앙에서 끝남
 *  - 출발 전에 서버에 MOVE,x,y로 그 칸을 예약 → 두 카트가 같은 칸이나 바로 옆 칸으로 가지 않음 (항상 한 칸 이상 떨어짐)
 *  - 배터리가 닳아 느려지면 테이프까지 걸린 시간으로 알아채서 이동 시간을 자동으로 늘림
 *  - HIT 받으면 그 순간 바로 사이렌. 이동 중이면 칸 중앙까지 간 뒤 남은 시간 동안 정지 → 원래 방향 확인 → RECOVER
 *  - 터널은 위·아래(N/S)로만 통과: (4,0)↔(4,1)↔(4,2), (1,3)↔(1,4)↔(1,5). 좌·우는 벽 (이동·공격 모두 막힘)
 *    터널 출입은 그늘/벽 때문에 센서가 헷갈리므로 테이프·적외선 없이 시간으로 한 칸 이동
 *
 *  ★ 업로드 전에 CART 한 글자만 확인하세요 ('A' 또는 'B')
 *  ★ 켤 때: 쉴드 스위치 1 → "삑삑"(자이로 영점 완료) → 2   (START 전까지 서보 신호가 꺼져 있어 바퀴가 안 움직임)
 *  ★ 출발 위치: A는 (0,0)에서 E,  B는 (5,5)에서 W를 보게
 *
 *  [서버 없이 테스트] 시리얼 모니터(9600, 새 줄)에 서버 명령을 직접 입력할 수 있어요
 *     INIT,0,0,E
 *     MAP,123512312351231235123512351231235123   (36글자: 0=꺼짐, 1/2/3/5=점수, T=함정)
 *     START
 *   (서버가 없으면 MOVE 예약 답이 안 오므로 0.8초 기다린 뒤 그냥 출발)
 *
 *  [전체 흐름]
 *   setup() : 자이로 영점 → "삑삑" → 서버에 HELLO  (서보는 START 때 연결)
 *   loop()  : 명령 받기 → 스턴 처리 → 공격 시도 → 다음 칸 계획
 *             → 회전 → 앞 확인(적외선) → 서버에 칸 예약 → 한 칸 전진 → 도착 알림(서버가 칸 획득)
 *
 *  [좌표]  x = 왼쪽→오른쪽 (0~5),  y = 위→아래 (0~5)
 *          방향 N = 위(y-1), E = 오른쪽(x+1), S = 아래(y+1), W = 왼쪽(x-1)
 * ================================================================
 */
#include <SoftwareSerial.h>   // HC-06 블루투스 (D10, D11)
#include <Servo.h>            // 연속회전 서보 (바퀴)
#include <Wire.h>             // I2C (MPU6050 자이로)

// ===================== 카트 선택 =====================
const char CART = 'A';            // ← 'A' 또는 'B'

// ===================== 카트별 측정값 =====================
// 주행 속도 (%) : 85 = 처음 속도, 낮출수록 느림. move_test와 같은 값으로 맞추세요
// (속도는 여기서만 조절. DRIVE_US까지 같이 낮추면 바퀴가 멈칫하거나 안 돌 수 있음)
const int DRIVE_PCT = 65;
const float SLOW = 85.0 / DRIVE_PCT;      // 85% 때보다 몇 배 오래 걸리는지 (시간 자동 조정용)

//                 테이프 기준   자이로   테이프 후 이동(ms) ← DRIVE_PCT 속도에서의 값
//  - 테이프 기준: 컬러센서 밝기(C)가 이 값보다 작으면 "검은 테이프 위"
//  - 자이로: 왼쪽으로 돌 때 각도가 +가 되도록 하는 부호
//  - 테이프 후 이동: 테이프를 지난 뒤 칸 중앙까지 더 달리는 시간 (move_test로 f 해보고 +/-로 맞추기)
const float TAPE_A = 32.0;   const int GYRO_A = -1;   const int CENTER_A = 1440;
const float TAPE_B = 370.0;  const int GYRO_B = -1;   const int CENTER_B = 1370;
//                 꺼진 칸 G/R      꺼진 칸 B/R      켜진 칸 판정 차이
const float OFF_GR_A = 0.92;  const float OFF_BR_A = 1.25;  const float LIT_A = 0.10;
const float OFF_GR_B = 0.97;  const float OFF_BR_B = 1.28;  const float LIT_B = 0.12;

// 서보 정지값 (멈춰 있어야 할 때 바퀴가 살짝 돌면 1485~1515 사이로 조정)
const int STOP_L_A = 1500, STOP_R_A = 1500;
const int STOP_L_B = 1500, STOP_R_B = 1500;
// 직진 트림 (%): 똑바로 가라고 했는데 오른쪽으로 휘면 TRIM_R +3, 왼쪽으로 휘면 TRIM_L +3
const int TRIM_L_A = 0, TRIM_R_A = 0;
const int TRIM_L_B = 0, TRIM_R_B = 6;     // B: 오른쪽으로 조금 휨 → 오른쪽 바퀴 +6% (3에서도 오른쪽으로 휘어서 올림)

// CART 글자에 따라 위의 A/B 값 중 하나를 골라 실제로 쓰는 값
const float TAPE_C_MAX = (CART == 'A') ? TAPE_A   : TAPE_B;
const int   GYRO_SIGN  = (CART == 'A') ? GYRO_A   : GYRO_B;
const int   CENTER_MS  = (CART == 'A') ? CENTER_A : CENTER_B;
const float OFF_GR     = (CART == 'A') ? OFF_GR_A : OFF_GR_B;
const float OFF_BR     = (CART == 'A') ? OFF_BR_A : OFF_BR_B;
const float LIT_DIST   = (CART == 'A') ? LIT_A    : LIT_B;
const int   STOP_L     = (CART == 'A') ? STOP_L_A : STOP_L_B;
const int   STOP_R     = (CART == 'A') ? STOP_R_A : STOP_R_B;
const int   TRIM_L     = (CART == 'A') ? TRIM_L_A : TRIM_L_B;
const int   TRIM_R     = (CART == 'A') ? TRIM_R_A : TRIM_R_B;

// (참고) 칸 획득은 서버가 도착 위치로 자동 처리. 아래 tileLit()과 색 비율 값은 지금 게임에서는 쓰지 않음
const byte ATTACK_RANGE = 2;      // 공격 사거리 (직선 칸 수, 서버 ATTACK_RANGE와 같게)

// ===================== 핀 =====================
const int PIN_IR_RX   = 3;    // 적외선 수신기 OUT (감지되면 LOW)
const int PIN_BUZZER  = 4;    // 부저
const int PIN_LED     = 7;    // 상태 LED
const int PIN_IR_LED  = 9;    // 적외선 송신 LED (4.7kΩ, 38kHz)
const int PIN_BT_RX   = 10;   // HC-06 TXD → 아두이노가 받는 선
const int PIN_BT_TX   = 11;   // HC-06 RXD ← 아두이노가 보내는 선 (1k/2k 분압)
const int PIN_SERVO_R = 12;   // 오른쪽 바퀴 서보
const int PIN_SERVO_L = 13;   // 왼쪽 바퀴 서보
const int PIN_CDS     = A0;   // 조도 센서 (터널 감지)
const int PIN_S2 = A1, PIN_S3 = A2, PIN_OUT = A3;   // 컬러센서 TCS3200

// ===================== 주행 설정 =====================
const int DIR_L = +1, DIR_R = -1;         // 바퀴 방향 (오른쪽 서보는 반대로 달려 있어서 -1)
const int DRIVE_US     = 70;              // 100% 속도일 때 정지값에서 벗어나는 펄스 폭 (µs). 속도는 DRIVE_PCT로!
const int TURN_US      = 60;              // 제자리 회전 속도 (µs)
const int TURN_SLOW_US = 45;              // 목표 각도에 가까워지면 이 속도로 마무리 (덜 돌면 TURN_EARLY를 3으로)
const float TURN_SLOW_DEG = 25;           // 남은 각도가 이보다 작으면 감속
const int TURN_EARLY   = 5;               // 목표보다 몇 도 일찍 멈출지 (관성 보정)
const float STEER_K    = 6.0;             // 직진 중 1도 틀어질 때 좌우 바퀴 속도 차이 (%)
const int STEER_MAX    = 20;              // 방향 보정 최대치 (%) - 한쪽 바퀴가 너무 느려져 서버리지 않게
// 스턴(피격) 동작: 0 = 제자리에 멈춰서 사이렌만 (방향을 잃지 않음, 추천)
//                 1 = 천천히 딱 한 바퀴(360°) 돈 뒤 남은 시간은 멈춰 있음
// (예전처럼 스턴 내내 빠르게 돌면 자이로 오차가 쌓여서 방향을 잃음)
const byte STUN_MODE   = 0;
const float TUNNEL_DARK_RATIO = 0.88;     // 조도가 시작 때 밝기의 88%보다 낮으면 "어두움(터널)"

// ===================== 장애물 / 예약 =====================
const unsigned long IR_WAIT_MAX_MS    = 4000;  // 가는 도중 앞이 막히면 최대 이만큼 기다림 (넘으면 오감지로 보고 계속)
const unsigned long OBSTACLE_AVOID_MS = 3000;  // 출발 전에 앞이 막혀 있으면 그 방향을 이 시간 동안 빼고 계획
const unsigned long MOVE_REPLY_MS     = 800;   // 서버 예약 답(GO / NO,MOVE) 기다리는 시간

// ===================== 게임 =====================
const byte GRID = 6;
const int8_t TRAP = -2;
const int8_t DX[4] = {0, 1, 0, -1};       // N E S W 방향으로 한 칸 갈 때 x 변화
const int8_t DY[4] = {-1, 0, 1, 0};       //                                y 변화
const char HCH[5] = "NESW";               // 방향 번호 → 글자 (0=N 1=E 2=S 3=W)

// 한 칸 전진 결과
//  OK: 다음 칸 중앙 도착 / FAIL: 방향 오류·시간 초과 / ABORT: 이동 중 STOP 받음
const byte MOVE_OK = 0, MOVE_FAIL = 2, MOVE_ABORT = 3;

// ================================================================
//  전역 변수
// ================================================================
SoftwareSerial bt(PIN_BT_RX, PIN_BT_TX);
Servo servoL, servoR;

int8_t tileVal[GRID * GRID];            // 카트가 기억하는 맵: 0 꺼짐, 1/2/3/5 점수, -2 함정
byte posX, posY, heading;               // 내 위치와 방향 (0=N 1=E 2=S 3=W)
byte oppX = 255, oppY = 255;            // 상대 위치 (모르면 255)
bool oppMoving = false;                 // 상대가 다음 칸으로 이동 중인지 (서버가 OPP에 M으로 알려줌)
byte oppTX = 255, oppTY = 255;          // 상대가 가고 있는 칸

bool running = false;                   // START ~ STOP 사이 (게임 중)
bool motorsLocked = false;              // ATK 후 서버의 RESUME 기다리는 중
byte atkResult = 0;                     // 0=답 없음, 1=OK,ATK, 2=NO,ATK
byte moveReply = 0;                     // 0=답 없음, 1=GO, 2=NO,MOVE
unsigned long stunMs = 0;               // 받은 HIT의 스턴 시간 (0이면 없음, loop에서 처리)
unsigned long stunStartMs = 0;          // HIT 받은 시각 (사이렌은 이때부터 바로 울림, 스턴 시간도 이때부터 계산)
bool sirenOn = false;                   // 피격 사이렌이 울리는 중
bool claimPending = false;              // TILE 요청 후 서버 답을 기다리는 중
unsigned long lastRxMs = 0, lastAttackTry = 0, lastAtkSent = 0;
unsigned long beepUntil = 0;            // 부저가 울리는 동안은 적외선 tone()을 쓰지 않음 (우노는 tone 하나만 가능)
unsigned long blockedUntil[4] = {0, 0, 0, 0};   // 지금 칸에서 방향별로 "막힘" 표시가 끝나는 시각
bool stunnedNow = false;
float speedFactor = 1.0;                // 속도 자동 보정: 1.0 = 처음 속도, 1.2 = 20% 느려짐 (아래 '속도 자동 보정' 참고)
unsigned long tapeRefMs = 0;            // 첫 이동에서 테이프까지 걸린 시간 (0이면 아직 없음)

// 자이로 (±500°/s 범위 → 65.5 = 1°/s)
const int MPU = 0x68;
float biasZ = 0;                        // 가만히 있을 때 Z축 값 (영점)
float angle = 0;                        // 누적 회전 각도 (왼쪽 +, 오른쪽 -)
float targetHeading = 0;                // 지금 바라봐야 하는 각도 (회전할 때마다 ±90)
unsigned long lastUs = 0;

// 조도 (터널)
int cdsBase = 0; byte darkCount = 0; bool inTunnel = false;

char rxBuf[50]; byte rxLen = 0;         // 블루투스 한 줄 버퍼
char pcBuf[50]; byte pcLen = 0;         // USB 시리얼 한 줄 버퍼 (테스트용)

void readLines(Stream& s, char* buf, byte& len);
void handleCommand(char* c);
void poll();

// ================================================================
//  유틸
// ================================================================
inline byte idx(byte x, byte y) { return y * GRID + x; }
inline bool inGrid(int x, int y) { return x >= 0 && y >= 0 && x < GRID && y < GRID; }
bool isTunnel(int x, int y) { return (x == 4 && y == 1) || (x == 1 && y == 4); }   // 터널 칸 (4,1), (1,4)
void clearBlocked() { for (byte i = 0; i < 4; i++) blockedUntil[i] = 0; }

void beep(int f, int ms) {
  tone(PIN_BUZZER, f, ms);
  unsigned long endAt = millis() + (unsigned long)ms;
  if ((long)(endAt - beepUntil) > 0) beepUntil = endAt;
}
void waitPoll(unsigned long ms) {       // 기다리는 동안에도 명령 받기 / 자이로 계산
  unsigned long t = millis();
  while (millis() - t < ms) poll();
}

// ================================================================
//  모터 (게임 중이 아니면 서보 신호를 끊어서 미세 회전 차단)
// ================================================================
void attachMotors() {
  if (!servoL.attached()) { servoL.writeMicroseconds(STOP_L); servoL.attach(PIN_SERVO_L); }
  if (!servoR.attached()) { servoR.writeMicroseconds(STOP_R); servoR.attach(PIN_SERVO_R); }
}
void detachMotors() {
  if (servoL.attached()) { servoL.writeMicroseconds(STOP_L); servoL.detach(); }
  if (servoR.attached()) { servoR.writeMicroseconds(STOP_R); servoR.detach(); }
  pinMode(PIN_SERVO_L, OUTPUT); digitalWrite(PIN_SERVO_L, LOW);
  pinMode(PIN_SERVO_R, OUTPUT); digitalWrite(PIN_SERVO_R, LOW);
}
// 좌우 바퀴 속도 -100 ~ 100 (%) , 앞으로가 +  (트림은 속도 크기에 더함)
void drive(int l, int r) {
  if (!servoL.attached() || !servoR.attached()) return;
  if (l > 0) l += TRIM_L; else if (l < 0) l -= TRIM_L;
  if (r > 0) r += TRIM_R; else if (r < 0) r -= TRIM_R;
  l = constrain(l, -100, 100); r = constrain(r, -100, 100);
  servoL.writeMicroseconds(STOP_L + DIR_L * DRIVE_US * l / 100);
  servoR.writeMicroseconds(STOP_R + DIR_R * DRIVE_US * r / 100);
}
void spin(int dir, int us) {      // +1 오른쪽(각도 감소), -1 왼쪽
  if (!servoL.attached() || !servoR.attached()) return;
  servoL.writeMicroseconds(STOP_L + DIR_L * us * dir);
  servoR.writeMicroseconds(STOP_R - DIR_R * us * dir);
}
void stopMotors() {
  if (servoL.attached()) servoL.writeMicroseconds(STOP_L);
  if (servoR.attached()) servoR.writeMicroseconds(STOP_R);
}

// ================================================================
//  자이로 (MPU6050)
// ================================================================
bool mpuInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);                                                      // 배선 문제로 멈추지 않게
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0);                          // 절전 해제
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(3);    Wire.endTransmission(); // 저역 필터
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // ±500°/s (스턴 고속 회전도 측정)
  return true;
}
float rawZ() {                          // Z축 회전 속도 (°/s)
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  if (Wire.available() < 2) return 0;
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v / 65.5;
}
// 가만히 있을 때의 값을 평균내서 영점으로. 도중에 움직이면 다시 잡음
void calibrateGyro() {
  for (byte tries = 0; tries < 5; tries++) {
    float sum = 0, lo = 1000, hi = -1000;
    for (int i = 0; i < 500; i++) {
      float v = rawZ();
      sum += v; if (v < lo) lo = v; if (v > hi) hi = v;
      delay(3);
    }
    if (hi - lo < 4.0) {
      biasZ = sum / 500;
      angle = 0; targetHeading = 0; lastUs = micros();
      return;
    }
    Serial.println(F("  영점 잡는 중 움직임 감지 → 다시"));
    beep(400, 100);
  }
  Serial.println(F("  영점: 계속 흔들려서 마지막 값으로 진행"));
}
// 회전 속도 × 지난 시간 = 돈 각도 → angle에 누적 (자주 불러야 정확함)
void updateAngle() {
  unsigned long now = micros();
  float dt = (now - lastUs) / 1e6;
  lastUs = now;
  float rate = GYRO_SIGN * (rawZ() - biasZ);
  if (abs(rate) < 0.3) rate = 0;
  angle += rate * dt;
}

// ================================================================
//  센서
// ================================================================
// 컬러센서 한 채널: (L,L)=빨강 (H,H)=초록 (L,H)=파랑 (H,L)=밝기.  10000/펄스 → 클수록 밝음
float readCh(bool s2, bool s3) {
  digitalWrite(PIN_S2, s2); digitalWrite(PIN_S3, s3);
  unsigned long p = pulseIn(PIN_OUT, LOW, 20000);
  return p ? 10000.0 / p : 0;
}
float readClear() { return readCh(HIGH, LOW); }

// 켜진 칸인지: 꺼진 칸의 색 비율과 얼마나 다른지로 판단
bool tileLit() {
  float r = 0, g = 0, b = 0;
  for (byte i = 0; i < 5; i++) {
    r += readCh(LOW, LOW); g += readCh(HIGH, HIGH); b += readCh(LOW, HIGH);
    readLines(bt, rxBuf, rxLen);        // 블루투스 수신 버퍼가 넘치지 않게
  }
  if (r < 0.01) return false;
  float d = abs(g / r - OFF_GR) + abs(b / r - OFF_BR);
  Serial.print(F("  컬러 차이 ")); Serial.print(d, 2);
  Serial.println(d > LIT_DIST ? F(" → 켜짐") : F(" → 꺼짐"));
  return d > LIT_DIST;
}

// 적외선 한 번: 앞 약 한 칸 안에 물체가 있으면 true (장애물 감지 전용)
bool irBlocked() {
  if ((long)(millis() - beepUntil) < 0) return false;   // 부저가 울리는 중이면 건너뜀 (tone 충돌)
  tone(PIN_IR_LED, 38000);
  delay(1);
  bool hit = digitalRead(PIN_IR_RX) == LOW;
  noTone(PIN_IR_LED);
  digitalWrite(PIN_IR_LED, LOW);
  return hit;
}
// 3번 중 2번 이상 감지되면 진짜
bool irConfirm() {
  byte hits = 0;
  for (byte i = 0; i < 3; i++) { if (irBlocked()) hits++; waitPoll(15); }
  return hits >= 2;
}

int readCds() { long s = 0; for (byte i = 0; i < 8; i++) s += analogRead(PIN_CDS); return s / 8; }

// 0.1초마다 조도 확인 → 3번 연속 어두우면 터널 진입 경고음 (점수 판정은 서버)
void checkTunnel() {
  static unsigned long last = 0;
  if (cdsBase == 0 || millis() - last < 100) return;
  last = millis();
  bool dark = readCds() < cdsBase * TUNNEL_DARK_RATIO;
  darkCount = dark ? min((int)darkCount + 1, 5) : 0;
  bool now = darkCount >= 3;
  if (now && !inTunnel) { beep(700, 250); Serial.println(F("[터널] 진입! 킬존 주의")); }
  inTunnel = now;
}

// 상태 LED: 스턴 아주 빠르게 / 게임 중 켜짐 / 대기 1초 간격 / 서버 끊김 0.4초 간격
void updateStatusLed() {
  unsigned long t = millis();
  bool linked = lastRxMs && (t - lastRxMs < 8000);
  bool on = stunnedNow ? (t / 100) % 2 : (linked ? (running ? true : (t / 1000) % 2) : (t / 400) % 2);
  digitalWrite(PIN_LED, on);
}

// ================================================================
//  통신 (서버 ↔ 카트, 한 줄씩 텍스트)
// ================================================================
void sendMsg(const char* body) {
  bt.print(CART); bt.print(','); bt.print(body); bt.print('\n');
  Serial.print(F("[TX] ")); Serial.print(CART); Serial.print(','); Serial.println(body);
}
void sendPos() {
  char m[16];
  snprintf(m, sizeof(m), "POS,%d,%d,%c", posX, posY, HCH[heading]);
  sendMsg(m);
}
int headingFromChar(char c) {
  for (byte i = 0; i < 4; i++) if (HCH[i] == c) return i;
  return -1;
}

// 서버에서 받은 명령 한 줄 처리 (길이·범위를 확인해서 깨진 메시지는 무시)
void handleCommand(char* c) {
  lastRxMs = millis();
  if (strcmp(c, "PING") == 0) { sendMsg("PONG"); return; }
  Serial.print(F("[RX] ")); Serial.println(c);
  size_t clen = strlen(c);

  if (strcmp(c, "WELCOME") == 0) beep(1800, 80);
  else if (strncmp(c, "INIT,", 5) == 0 && clen >= 10 && c[6] == ',' && c[8] == ',') {   // INIT,x,y,H
    int x = c[5] - '0', y = c[7] - '0', h = headingFromChar(c[9]);
    if (inGrid(x, y) && h >= 0) { posX = x; posY = y; heading = h; oppX = 255; oppY = 255; oppMoving = false; clearBlocked(); }
  }
  else if (strncmp(c, "MAP,", 4) == 0 && clen >= 4 + GRID * GRID) {                      // MAP,36글자
    for (byte i = 0; i < GRID * GRID; i++) {
      char ch = c[4 + i];
      tileVal[i] = (ch == 'T') ? TRAP : (ch >= '0' && ch <= '9') ? ch - '0' : 0;
    }
  }
  else if (strncmp(c, "OFF,", 4) == 0 && clen >= 7 && c[5] == ',') {                     // OFF,x,y
    int x = c[4] - '0', y = c[6] - '0';
    if (inGrid(x, y)) tileVal[idx(x, y)] = 0;
  }
  else if (strncmp(c, "OPP,", 4) == 0 && clen >= 7 && c[5] == ',') {                     // OPP,x,y,H[,M,tx,ty]
    int x = c[4] - '0', y = c[6] - '0';
    if (inGrid(x, y)) {
      oppX = x; oppY = y; oppMoving = false; oppTX = oppTY = 255;
      if (clen >= 15 && c[10] == 'M') {                 // 상대가 (tx,ty)로 이동 중
        int tx = c[12] - '0', ty = c[14] - '0';
        if (inGrid(tx, ty)) { oppMoving = true; oppTX = tx; oppTY = ty; }
      }
    }
  }
  else if (strcmp(c, "START") == 0) {
    if (!running) {                    // 새 게임 시작 (재연결로 START가 다시 와도 이동 중 방향은 유지)
      targetHeading = angle;           // 지금 바라보는 방향을 기준으로
      cdsBase = readCds();             // 지금 바닥 밝기를 터널 판정 기준으로
      clearBlocked();
      speedFactor = 1.0; tapeRefMs = 0; // 새 게임: 첫 이동에서 속도 기준을 다시 잼
    }
    running = true; motorsLocked = false; claimPending = false;
    attachMotors();
    beep(1500, 100);
  }
  else if (strcmp(c, "STOP") == 0) { running = false; motorsLocked = false; claimPending = false; stunMs = 0; sirenOn = false; noTone(PIN_BUZZER); stopMotors(); detachMotors(); }
  else if (strncmp(c, "END,", 4) == 0) {                                                  // END,a,b,승자
    running = false; motorsLocked = false; claimPending = false; stunMs = 0; sirenOn = false; noTone(PIN_BUZZER); stopMotors(); detachMotors();
    char* w = strrchr(c, ',');
    if (w && w[1] == CART) { beep(2000, 150); delay(170); beep(2500, 300); }   // 승리
    else beep(400, 400);
  }
  else if (strcmp(c, "RESUME") == 0)        motorsLocked = false;
  else if (strncmp(c, "HIT", 3) == 0) {                                                   // HIT,ms
    unsigned long ms = (clen > 4 && c[3] == ',') ? strtoul(c + 4, NULL, 10) : 2000;
    stunMs = constrain(ms, 500UL, 10000UL);
    stunStartMs = millis();
    motorsLocked = false; claimPending = false;
    sirenOn = true;                                  // 맞은 순간 바로 사이렌 (이동 중이어도)
    beepUntil = millis() + stunMs + 1000;            // 사이렌 동안 적외선 tone() 사용 안 함 (tone 충돌 방지)
    tone(PIN_BUZZER, 1600);
  }
  else if (strcmp(c, "TRAP") == 0)          { claimPending = false; tileVal[idx(posX, posY)] = 0; beep(300, 300); }
  else if (strncmp(c, "OK,TILE", 7) == 0)   { claimPending = false; tileVal[idx(posX, posY)] = 0; }   // 소리는 도착 순간에 이미 냄
  else if (strcmp(c, "NO,TILE,STUN") == 0)  claimPending = false;                        // 스턴이라 거부 → 칸은 그대로 (나중에 다시)
  else if (strcmp(c, "NO,TILE") == 0)       { claimPending = false; tileVal[idx(posX, posY)] = 0; }
  else if (strcmp(c, "OK,ATK") == 0)        { atkResult = 1; beep(1800, 120); }          // 명중 1단음 (2단음은 sendAttack에서)
  else if (strcmp(c, "NO,ATK") == 0)        atkResult = 2;
  else if (strcmp(c, "GO") == 0)            moveReply = 1;                                // 칸 예약 성공
  else if (strcmp(c, "NO,MOVE") == 0)       moveReply = 2;                                // 상대가 있거나 가는 중인 칸
  else if (strcmp(c, "RESET") == 0)         { clearBlocked(); beep(1000, 200); }
}

void readLines(Stream& s, char* buf, byte& len) {
  while (s.available()) {
    char ch = s.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      buf[len] = '\0';
      if (len > 0) handleCommand(buf);
      len = 0;
    } else if (len < 49) buf[len++] = ch;
  }
}
// 움직이는 동안에도 계속 불러서 명령을 놓치지 않게 (수신 + 자이로 + 터널 + 상태 LED)
// 피격 사이렌: 1600Hz / 900Hz를 0.14초마다 번갈아
void sirenTick() {
  static unsigned long last = 0;
  static bool high = false;
  if (!sirenOn || millis() - last < 140) return;
  last = millis(); high = !high;
  tone(PIN_BUZZER, high ? 1600 : 900);
}

void poll() {
  sirenTick();
  readLines(bt, rxBuf, rxLen);
  readLines(Serial, pcBuf, pcLen);     // USB로 서버 명령을 직접 넣어 테스트 가능
  updateAngle();
  checkTunnel();
  updateStatusLed();
}

// ================================================================
//  회전 (목표 근처에서 감속해서 너무 많이 도는 것 방지)
// ================================================================
void rotateToTarget() {
  while (targetHeading - angle > 180) targetHeading -= 360;    // 가장 가까운 쪽으로
  while (targetHeading - angle < -180) targetHeading += 360;
  float err = targetHeading - angle;
  if (abs(err) <= TURN_EARLY) return;
  int dir = (err < 0) ? +1 : -1;
  float sign = (err < 0) ? -1 : 1;
  unsigned long t0 = millis();
  while (millis() - t0 < 5000 && running) {        // 맞아도 회전은 끝까지 (방향 기록이 어긋나지 않게)
    poll();
    float rem = (targetHeading - angle) * sign;      // 남은 각도
    if (rem <= TURN_EARLY) break;
    spin(dir, (rem < TURN_SLOW_DEG) ? TURN_SLOW_US : TURN_US);
  }
  stopMotors();
  unsigned long t1 = millis();
  while (millis() - t1 < 250) poll();               // 관성으로 더 도는 것까지 각도에 반영
}

void turnToHeading(byte h) {
  int diff = (h - heading + 4) % 4;     // 1 오른쪽, 2 뒤로, 3 왼쪽
  if (diff == 0) return;
  if (diff == 1) targetHeading -= 90;
  else if (diff == 3) targetHeading += 90;
  else targetHeading -= 180;
  rotateToTarget();
  heading = h;                          // 목표 각도와 기록 방향을 항상 같이 바꿈
  if (running) sendPos();               // 방향이 바뀌면 서버에 알림 (공격 판정에 필요)
}

// ================================================================
//  한 칸 전진 (후진 없음, 항상 다음 칸 중앙에서 끝남)
// ================================================================
// 출발 직후 이 시간 동안은 어두워도 테이프로 보지 않음 (꺼진 칸·어두운 색 칸을 테이프로 착각 방지)
// 정상이면 테이프는 출발 후 약 0.8초(85% 속도) 뒤에 나옴 → 그 절반 남짓
const unsigned long TAPE_MIN_MS     = 450 * SLOW;
const byte TAPE_DARK_COUNT = 3;                              // 연속 이만큼 어두워야 테이프 (잡음 방지)
const unsigned long TAPE_TIMEOUT_MS = 1600 * SLOW;           // 이 시간 안에 테이프가 안 보이면 놓친 것
const unsigned long FULL_TILE_MS    = 950 * SLOW + CENTER_MS; // 테이프 없이 한 칸 가는 시간

// 속도 자동 보정 (배터리가 닳아 느려지면 "테이프 후 이동 시간"을 그만큼 늘림)
//  - 게임의 첫 이동(손으로 칸 중앙에 놓은 상태)에서 테이프까지 걸린 시간을 기준으로 저장
//  - 이후 이동마다 테이프까지 걸린 시간 ÷ 기준 = 느려진 비율 → 평균을 내서 천천히 반영
unsigned long centerNow() { return (unsigned long)(CENTER_MS * speedFactor); }
unsigned long fullTileNow() { return (unsigned long)(FULL_TILE_MS * speedFactor); }
void updateSpeed(unsigned long tapeMs) {
  if (tapeRefMs == 0) { tapeRefMs = tapeMs; Serial.print(F("  속도 기준 저장: 테이프까지 ")); Serial.print(tapeMs); Serial.println(F("ms")); return; }
  float ratio = constrain((float)tapeMs / tapeRefMs, 0.8, 1.6);
  speedFactor = 0.5 * speedFactor + 0.5 * ratio;      // 절반씩 반영 (한 번 튀는 값에 덜 흔들리게)
  speedFactor = constrain(speedFactor, 0.85, 1.6);
  Serial.print(F("  속도 보정 ×")); Serial.println(speedFactor, 2);
}
const unsigned long ON_TAPE_MAX_MS  = 800 * SLOW;            // 테이프 위에 이보다 오래 있으면 지난 걸로
const unsigned long MOVE_LIMIT_MS   = 5000 * SLOW;           // 무슨 일이 있어도 이 시간이면 정지 (기다린 시간 제외)

// 가는 도중 앞에 물체: 멈춰서 비킬 때까지 기다림 (최대 IR_WAIT_MAX_MS). 기다린 시간을 돌려줌
// gaveUp: 끝까지 안 비켜서 포기했으면 true (오감지로 보고 이번 이동에서는 적외선을 더 안 봄)
unsigned long waitObstacleClear(bool& gaveUp) {
  gaveUp = false;
  stopMotors();
  Serial.println(F("  앞에 물체 → 잠깐 멈춤 (비키면 계속)"));
  unsigned long t0 = millis(), lastIr = 0;
  byte clear = 0;
  while (running) {
    poll();
    if (millis() - lastIr > 50) {
      lastIr = millis();
      clear = irBlocked() ? 0 : clear + 1;
      if (clear >= 3) { Serial.println(F("  비켰음 → 계속 이동")); break; }
    }
    if (millis() - t0 > IR_WAIT_MAX_MS) { Serial.println(F("  계속 감지 → 오감지로 보고 계속 이동")); gaveUp = true; break; }
  }
  return millis() - t0;
}

// 자이로로 똑바로 가면서 칸 경계의 검은 테이프를 지나면 CENTER_MS 더 가서 칸 중앙에 정지
//  phase 0: 출발 칸 안, 테이프 찾는 중      phase 1: 테이프 위
//  phase 2: 테이프 지남 → CENTER_MS 뒤 정지  phase 3: 시간으로 한 칸 (터널 출입 / 테이프 놓침)
//  적외선은 phase 0~1에서만 확인 (다음 칸 안에 들어간 뒤엔 그 너머가 보일 수 있어서 안 봄)
byte forwardOneTile() {
  unsigned long t0 = millis(), lastIr = 0, passedAt = 0, tapeAt = 0;
  byte dark = 0, bright = 0, irHits = 0;
  unsigned int earlyDark = 0;                             // 출발 직후 무시한 어두운 값 개수 (확인용)
  bool irOff = false;                                     // 오감지로 판단하면 이번 이동에서 적외선 끔
  int nx = posX + DX[heading], ny = posY + DY[heading];
  bool tunnelMove = isTunnel(posX, posY) || isTunnel(nx, ny);
  byte phase = tunnelMove ? 3 : 0;
  if (tunnelMove) Serial.println(F("  터널 출입 → 시간으로 한 칸 이동"));

  while (true) {
    poll();
    if (!running) { stopMotors(); return MOVE_ABORT; }   // 이동 중 HIT은 무시하고 칸 중앙까지 간 뒤 스턴

    float err = angle - targetHeading;                    // + 이면 왼쪽으로 틀어짐
    if (abs(err) > 45) { stopMotors(); Serial.println(F("  방향 오류로 정지")); return MOVE_FAIL; }
    int corr = constrain((int)(STEER_K * err), -STEER_MAX, STEER_MAX);
    drive(DRIVE_PCT + corr, DRIVE_PCT - corr);

    if (!tunnelMove && !irOff && phase <= 1 && millis() - lastIr > 50) {
      lastIr = millis();
      irHits = irBlocked() ? irHits + 1 : 0;
      if (irHits >= 2) {                                  // 연속 2번 감지 → 기다렸다가 이어서
        unsigned long paused = waitObstacleClear(irOff);
        t0 += paused; tapeAt += paused;                   // 기다린 시간만큼 시간 기준을 뒤로 미룸
        irHits = 0; lastIr = millis();
        continue;
      }
    }

    if (phase == 3) {
      if (millis() - t0 >= fullTileNow()) { stopMotors(); return MOVE_OK; }
    } else {
      float c = readClear();
      if (phase == 0) {
        bool isDark = c < TAPE_C_MAX;
        if (millis() - t0 < TAPE_MIN_MS) {                // 출발 직후: 아직 테이프가 나올 수 없는 거리
          if (isDark) earlyDark++;
          dark = 0;
        } else {
          dark = isDark ? dark + 1 : 0;                   // 연속 TAPE_DARK_COUNT번 어두우면 테이프
        }
        if (dark >= TAPE_DARK_COUNT) {
          phase = 1; tapeAt = millis();
          Serial.print(F("  테이프 감지 ")); Serial.print(tapeAt - t0); Serial.print(F("ms (밝기 ")); Serial.print(c, 1); Serial.print(F(")"));
          if (earlyDark) { Serial.print(F("  ※ 출발 직후 어두운 값 ")); Serial.print((int)earlyDark); Serial.print(F("번 무시")); }
          Serial.println();
          updateSpeed(tapeAt - t0);
        } else if (millis() - t0 > TAPE_TIMEOUT_MS * speedFactor) {
          Serial.print(F("  테이프를 못 찾음 (밝기 ")); Serial.print(c, 1); Serial.println(F(") → 시간으로 한 칸 이동"));
          phase = 3;
        }
      } else if (phase == 1) {
        bright = (c >= TAPE_C_MAX) ? bright + 1 : 0;      // 연속 2번 밝으면 테이프 지남
        if (bright >= 2 || millis() - tapeAt > ON_TAPE_MAX_MS) { phase = 2; passedAt = millis(); }
      } else if (millis() - passedAt >= centerNow()) {
        stopMotors();
        return MOVE_OK;
      }
    }
    if (millis() - t0 > MOVE_LIMIT_MS * speedFactor) { stopMotors(); Serial.println(F("  이동 시간 초과")); return MOVE_FAIL; }
  }
}

// 서버에 다음 칸 예약 요청. NO,MOVE면 false (답이 없으면 서버 없이 테스트 중으로 보고 true)
bool requestMove(int nx, int ny) {
  char m[16];
  snprintf(m, sizeof(m), "MOVE,%d,%d", nx, ny);
  moveReply = 0;
  sendMsg(m);
  unsigned long t = millis();
  while (moveReply == 0 && millis() - t < MOVE_REPLY_MS && running) poll();
  return moveReply != 2;
}

// ================================================================
//  길 찾기 (BFS)
// ================================================================
bool canStep(int x, int y, byte d) {
  int nx = x + DX[d], ny = y + DY[d];
  if (!inGrid(nx, ny)) return false;                                                // 바닥 밖
  if (x == posX && y == posY && (long)(millis() - blockedUntil[d]) < 0) return false; // 방금 막혔던 방향
  if (oppX != 255 && abs(nx - (int)oppX) + abs(ny - (int)oppY) <= 1) return false;  // 상대 칸과 그 바로 옆 칸 (한 칸 띄워서 충돌 방지)
  if (oppMoving && abs(nx - (int)oppTX) + abs(ny - (int)oppTY) <= 1) return false;  // 상대가 가는 칸과 그 옆 칸
  if (tileVal[idx(nx, ny)] == TRAP) return false;                                    // 함정
  if ((isTunnel(x, y) || isTunnel(nx, ny)) && DX[d] != 0) return false;             // 터널 좌·우 벽
  return true;
}

// 다음에 갈 방향 (-1이면 갈 곳 없음)
// 1) 바로 옆 칸 우선: 앞뒤좌우 중 갈 수 있는 켜진 칸 가운데 점수가 가장 높은 칸
//    (터널 칸은 실제 점수처럼 2배. 점수가 같으면 덜 도는 쪽: 직진 > 옆 > 뒤)
// 2) 옆 네 칸이 모두 꺼져 있거나 못 가면: 가장 가까운 켜진 칸으로 가는 첫 방향 (BFS)
//    (거리가 같으면 점수 높은 칸, 그다음 덜 도는 쪽)
// 함정 칸, 상대가 있는 칸, 터널 벽 방향, 방금 막혔던 방향은 제외
int turnCost(byte d) { return (d == heading) ? 0 : ((d + 2) % 4 == heading ? 2 : 1); }

int planNextMove() {
  // ---- 1) 바로 옆 칸 ----
  int bestDir = -1; long bestScore = -1;
  for (byte d = 0; d < 4; d++) {
    if (!canStep(posX, posY, d)) continue;
    int nx = posX + DX[d], ny = posY + DY[d];
    int8_t v = tileVal[idx(nx, ny)];
    if (v <= 0) continue;
    long score = (long)v * (isTunnel(nx, ny) ? 2 : 1) * 10 - turnCost(d);   // 점수가 먼저, 회전은 같은 점수일 때만
    if (score > bestScore) { bestScore = score; bestDir = d; }
  }
  if (bestDir >= 0) {
    Serial.print(F("[계획] 옆 칸 ")); Serial.print(HCH[bestDir]);
    Serial.print(F(" (")); Serial.print((int)((bestScore + 2) / 10)); Serial.println(F("점)"));
    return bestDir;
  }

  // ---- 2) 옆이 모두 꺼짐 → 가장 가까운 켜진 칸 찾기 (BFS) ----
  byte dist[GRID * GRID], first[GRID * GRID], queue[GRID * GRID];
  for (byte i = 0; i < GRID * GRID; i++) dist[i] = 255;
  byte head = 0, tail = 0, s = idx(posX, posY);
  dist[s] = 0; first[s] = 255; queue[tail++] = s;
  while (head < tail) {
    byte cur = queue[head++];
    byte cx = cur % GRID, cy = cur / GRID;
    for (byte d = 0; d < 4; d++) {
      if (!canStep(cx, cy, d)) continue;
      byte n = idx(cx + DX[d], cy + DY[d]);
      if (dist[n] != 255) continue;
      dist[n] = dist[cur] + 1;
      first[n] = (cur == s) ? d : first[cur];
      queue[tail++] = n;
    }
  }
  byte bestDist = 255; bestScore = -1;
  for (byte i = 0; i < GRID * GRID; i++) {
    if (i == s || dist[i] == 255 || tileVal[i] <= 0) continue;
    long score = (long)tileVal[i] * (isTunnel(i % GRID, i / GRID) ? 2 : 1) * 10 - turnCost(first[i]);
    if (dist[i] < bestDist || (dist[i] == bestDist && score > bestScore)) {
      bestDist = dist[i]; bestScore = score; bestDir = first[i];
    }
  }
  if (bestDir >= 0) {
    Serial.print(F("[계획] 가장 가까운 점수 칸까지 ")); Serial.print(bestDist);
    Serial.print(F("칸, 방향 ")); Serial.println(HCH[bestDir]);
  }
  return bestDir;
}

// ================================================================
//  행동 (공격 · 스턴)
// ================================================================
void waitResume() {
  motorsLocked = true;
  unsigned long t = millis();
  while (motorsLocked && millis() - t < 1500 && running && !stunMs) poll();
  motorsLocked = false;
}

// 서버에 ATK (0.8초에 한 번까지). 맞았는지는 서버가 좌표로 판정
void sendAttack() {
  if (millis() - lastAtkSent < 800) return;
  lastAtkSent = millis();
  atkResult = 0;
  sendMsg("ATK");
  waitResume();
  if (atkResult == 1 && running && !stunMs) { waitPoll(130); beep(2600, 180); }   // 명중 2단음 (삐-삑!)
}

// (tx,ty)가 직선 ATTACK_RANGE칸 안에 있으면 그 방향 (터널 좌·우 벽에 막히면 안 됨). 없으면 -1
int attackDirTo(int tx, int ty) {
  for (byte d = 0; d < 4; d++) {
    int cx = posX, cy = posY;
    for (byte step = 1; step <= ATTACK_RANGE; step++) {
      int nx = cx + DX[d], ny = cy + DY[d];
      if (!inGrid(nx, ny)) break;
      if ((isTunnel(cx, cy) || isTunnel(nx, ny)) && DX[d] != 0) break;   // 터널 벽 너머로는 공격 안 함
      if (nx == tx && ny == ty) return d;
      cx = nx; cy = ny;
    }
  }
  return -1;
}

const unsigned long AIM_SETTLE_MS  = 300;    // 회전을 마친 뒤 멈춰서 최신 상대 위치를 받는 시간
const unsigned long ARRIVE_WAIT_MS = 4000;   // 상대가 사거리 안 칸으로 오는 중이면 도착을 기다리는 최대 시간

// 공격: 회전하면서는 쏘지 않음. 돌아서 멈춘 뒤 상대가 아직 사거리 안에 있는지 다시 확인하고 ATK
//  - 상대가 멈춰 있으면: 그쪽으로 돌기 → 잠깐 정지 → 다시 확인 → 공격
//  - 상대가 이동 중이면 (이미 떠난 칸을 쏘지 않도록) 가는 칸이 사거리 안일 때만
//    그쪽을 보고 도착을 기다렸다가 → 다시 확인 → 공격
bool tryAttack() {
  if (oppX == 255 || millis() - lastAttackTry < 2000) return false;
  int d;
  if (oppMoving) {
    d = attackDirTo(oppTX, oppTY);
    if (d < 0) return false;
    lastAttackTry = millis();
    Serial.println(F("[공격] 상대가 사거리 안으로 오는 중 → 조준하고 도착 기다림"));
    turnToHeading(d);
    unsigned long t = millis();
    while (oppMoving && millis() - t < ARRIVE_WAIT_MS && running && !stunMs) poll();
  } else {
    d = attackDirTo(oppX, oppY);
    if (d < 0) return false;
    lastAttackTry = millis();
    Serial.println(F("[공격] 사거리 안에 상대 → 돌아서 확인"));
    turnToHeading(d);
  }
  if (stunMs || !running) return false;
  waitPoll(AIM_SETTLE_MS);                              // 회전이 완전히 끝나고 최신 위치를 받은 뒤
  if (stunMs || !running) return false;
  if (oppMoving || attackDirTo(oppX, oppY) != (int)heading) {
    Serial.println(F("  상대가 사거리를 벗어났거나 이동 중 → 공격 취소"));
    return false;
  }
  sendAttack();
  return true;
}

// 스턴: 맞은 순간부터 사이렌이 울리고(이동 중이었으면 칸 중앙까지 간 뒤) 남은 시간 동안 제자리 정지
//       (STUN_MODE 1이면 천천히 한 바퀴). 서버가 맞은 칸 바닥 LED도 깜빡여 줌
//       끝나면 원래 방향인지 자이로로 확인해서 맞추고 RECOVER (서버는 이때 지금 칸 점수를 처리)
void doStun(unsigned long ms) {
  unsigned long elapsed = millis() - stunStartMs;                 // 이동을 마치느라 이미 지난 시간
  unsigned long remain = (ms > elapsed) ? ms - elapsed : 0;
  Serial.print(F("[스턴] ")); Serial.print(ms); Serial.print(F("ms (남은 ")); Serial.print(remain); Serial.println(F("ms)"));
  stunnedNow = true;
  sirenOn = true;
  attachMotors();
  stopMotors();
  bool spinning = (STUN_MODE == 1);
  float startAngle = angle;
  unsigned long t = millis();
  while (millis() - t < remain && running) {
    poll();                                                       // 사이렌은 poll 안에서 계속
    if (spinning) {
      float turned = startAngle - angle;                          // 오른쪽으로 돈 각도
      float rem = 360 - TURN_EARLY - turned;
      if (rem <= 0) { stopMotors(); spinning = false; }           // 딱 한 바퀴 → 멈춤
      else spin(+1, (rem < TURN_SLOW_DEG) ? TURN_SLOW_US : TURN_US);
    }
  }
  stopMotors();
  sirenOn = false;
  noTone(PIN_BUZZER);
  beepUntil = millis();
  stunnedNow = false;
  if (!running) { detachMotors(); return; }
  rotateToTarget();                                               // 원래 방향과 다르면 맞춤
  sendMsg("RECOVER");
}

// ================================================================
//  시작
// ================================================================
void setup() {
  Serial.begin(9600);
  bt.begin(9600);
  pinMode(PIN_IR_RX, INPUT); pinMode(PIN_IR_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_S2, OUTPUT); pinMode(PIN_S3, OUTPUT); pinMode(PIN_OUT, INPUT);
  detachMotors();                                      // START 전까지 서보 신호 없음 (바퀴 미세 회전 방지)

  if (CART == 'A') { posX = 0; posY = 0; heading = 1; }   // (0,0) E  (서버가 INIT으로 다시 알려줌)
  else             { posX = 5; posY = 5; heading = 3; }   // (5,5) W

  Serial.print(F("카트 ")); Serial.print(CART); Serial.println(F(" 시작. 자이로 영점 (움직이지 마세요)"));
  if (!mpuInit()) Serial.println(F("MPU6050 응답 없음!"));
  calibrateGyro();

  beep(1500, 80); delay(150); beep(1500, 80);          // 삑삑 = 영점 완료, 이제 스위치를 2로
  Serial.println(F("준비 완료 (삑삑). 쉴드 스위치를 2로 올리세요. 서버의 START를 기다리는 중"));
  sendMsg("HELLO");
}

// ================================================================
//  반복
// ================================================================
void loop() {
  poll();

  if (stunMs) { unsigned long ms = stunMs; stunMs = 0; doStun(ms); return; }   // HIT 받았으면 스턴 먼저
  if (!running) { detachMotors(); return; }

  // 1) 상대가 직선 2칸 안에 있으면 공격
  if (tryAttack()) return;

  // 2) 다음 칸 정하기
  int d = planNextMove();
  if (d < 0) { waitPoll(300); return; }               // 갈 곳이 없으면 잠깐 기다림

  // 3) 회전
  turnToHeading(d);
  if (stunMs || !running) return;

  // 4) 칸 중앙에서 앞 확인 → 막혀 있으면 그 방향은 잠시 빼고 다시 계획 (다른 쪽으로 돎)
  int nx = posX + DX[heading], ny = posY + DY[heading];
  bool tunnelMove = isTunnel(posX, posY) || isTunnel(nx, ny);
  if (!tunnelMove && irConfirm()) {
    Serial.println(F("[출발 전] 앞에 물체 → 다른 방향으로"));
    blockedUntil[heading] = millis() + OBSTACLE_AVOID_MS;
    return;
  }

  // 5) 서버에 칸 예약 (상대가 있거나 가는 중인 칸이면 거절)
  if (!requestMove(nx, ny)) {
    Serial.println(F("[예약 거절] 상대가 그 칸에 있거나 가는 중 → 다른 방향으로"));
    blockedUntil[heading] = millis() + 1500;
    waitPoll(200);
    return;
  }
  if (stunMs || !running) {             // 예약 기다리는 사이 맞았으면 출발하지 않음 → 예약 취소(제자리 POS)
    sendPos();
    return;
  }

  // 6) 한 칸 전진 → 도착하면 위치 알림 (서버가 이 칸을 자동으로 획득 처리)
  byte r = forwardOneTile();
  if (r == MOVE_OK) {
    posX = nx; posY = ny;
    clearBlocked();
    if (tileVal[idx(posX, posY)] > 0 && !stunMs) beep(2000, 120);   // 점수 칸 도착 → 바로 삑 (맞은 상태면 사이렌 유지)
    sendPos();
    waitPoll(150);                     // 서버의 OK,TILE / OFF / TRAP 답을 받을 시간
  } else if (r == MOVE_FAIL) {
    waitPoll(500);
  }
}
