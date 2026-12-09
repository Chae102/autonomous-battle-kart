/*
 * 바닥 LED 컨트롤러 (6x6 맵, 스트립 2개를 한 줄로 연결)
 *
 * [배치]  데이터: 우노 D6 → 스트립 A → (연결) → 스트립 B
 *  - 스트립 A: 위쪽 3줄 (y = 0, 1, 2)   스트립 B: 아래쪽 3줄 (y = 3, 4, 5)
 *  - 스트립 A 앞쪽 4개(0~3번)는 사용 안 함 → 4번 LED부터 첫 칸
 *  - 스트립 B도 앞쪽 4개는 사용 안 함 (GAP_AB)
 *  - 한 칸에 LED 12개, ㄹ자 배치
 *
 *        x=0    x=1    x=2    x=3    x=4    x=5
 *  y=0  [ ←← ][    ][    ][    ][    ][ ←4 ]   스트립 A 1번째 줄 (오→왼)
 *  y=1  [ →→ ][    ][    ][    ][    ][ →→ ]   스트립 A 2번째 줄 (왼→오)
 *  y=2  [ ←← ][    ][    ][    ][    ][ ←← ]   스트립 A 3번째 줄 (오→왼)
 *  y=3  [ →  ][    ][    ][    ][    ][ →→ ]   스트립 B 1번째 줄 (왼→오)
 *  y=4  [ ←← ][    ][    ][    ][    ][ ←← ]   스트립 B 2번째 줄 (오→왼)
 *  y=5  [ →→ ][    ][    ][    ][    ][ →→ ]   스트립 B 3번째 줄 (왼→오)
 *
 * [시리얼 명령] 115200bps, 줄 끝 '\n'  (라즈베리파이 arena_server.py 와 호환)
 *   T,x,y,C   칸 (x,y) 색 지정. C = R / G / B / W(흰색) / X(끄기)
 *   SHOW      지정한 색을 실제로 표시 (응답: OK)
 *   CLEAR     전체 끄기
 *   TEST      배치 확인 테스트
 *   RGB       전체 빨강→초록→파랑 5초씩 (컬러센서 테스트용)
 */
#include <FastLED.h>

// ===================== 하드웨어 설정 =====================
#define PIN_DATA     6           // 우노: 6  /  ESP32: 16
#define BRIGHT       60          // 0~255
#define MAX_MA       5000        // 전원 합계 전류 제한 (mA). 충전기 1개면 2500
#define TEST_ON_BOOT true        // 켜질 때 배치 테스트 (라즈베리파이 서버와 연결할 때는 false)

// ===================== 배치 설정 =====================
#define GRID            6        // 6x6
#define ROWS_PER_STRIP  3        // 스트립 하나가 맡는 줄 수
#define LEDS_PER_TILE   12       // 한 칸 LED 수
#define ROW_GAP         0        // 줄이 꺾이는 곳에서 건너뛰는 LED 수 (없으면 0)
#define START_A         4        // 맨 앞에서 첫 칸(스트립 A) 전까지 안 쓰는 LED 수
#define GAP_AB          4        // 스트립 A 마지막 칸과 스트립 B 첫 칸 사이 안 쓰는 LED 수

// 스트립의 첫 줄이 위(y 작은 쪽)에서 시작하면 true, 아래에서 시작하면 false  {A, B}
const bool FROM_TOP[2]            = {true, true};
// 스트립의 첫 줄이 왼쪽→오른쪽이면 true, 오른쪽→왼쪽이면 false            {A, B}
const bool FIRST_LEFT_TO_RIGHT[2] = {false, true};   // A: ← → ←   /  B: → ← →

// 자동 계산
#define BLOCK_LEDS  (ROWS_PER_STRIP * GRID * LEDS_PER_TILE + (ROWS_PER_STRIP - 1) * ROW_GAP)
#define START_B     (START_A + BLOCK_LEDS + GAP_AB)
#define NUM_LEDS    (START_B + BLOCK_LEDS)

CRGB leds[NUM_LEDS];

// ===================== 색 (밝기 보정은 여기서) =====================
const CRGB COL_RED   = CRGB(255, 0, 0);
const CRGB COL_GREEN = CRGB(0, 200, 0);
const CRGB COL_BLUE  = CRGB(0, 0, 255);
const CRGB COL_WHITE = CRGB(180, 180, 180);

CRGB codeToColor(char c) {
  switch (c) {
    case 'R': return COL_RED;
    case 'G': return COL_GREEN;
    case 'B': return COL_BLUE;
    case 'W': return COL_WHITE;
    default:  return CRGB::Black;   // 'X' 등
  }
}

// ===================== 좌표 → LED 번호 =====================
// 칸 (x,y)의 첫 번째 LED 번호. 범위 밖이면 -1
int tileStart(uint8_t x, uint8_t y) {
  if (x >= GRID || y >= GRID) return -1;
  uint8_t s = y / ROWS_PER_STRIP;                  // 0 = A, 1 = B
  uint8_t r = y % ROWS_PER_STRIP;                  // 스트립 안에서 몇 번째 줄인지 (위에서부터)
  if (!FROM_TOP[s]) r = ROWS_PER_STRIP - 1 - r;
  bool l2r = ((r % 2) == 0) ? FIRST_LEFT_TO_RIGHT[s] : !FIRST_LEFT_TO_RIGHT[s];  // ㄹ자
  uint8_t col = l2r ? x : (GRID - 1 - x);
  int base = (s == 0) ? START_A : START_B;
  return base + (r * GRID + col) * LEDS_PER_TILE + r * ROW_GAP;
}

void setTile(uint8_t x, uint8_t y, CRGB color) {
  int first = tileStart(x, y);
  if (first < 0) return;
  for (int i = 0; i < LEDS_PER_TILE; i++) leds[first + i] = color;
}

void clearAll() {
  fill_solid(leds, NUM_LEDS, CRGB::Black);
}

// ===================== 배치 확인 테스트 =====================
void runTest() {
  Serial.println(F("[TEST] 1) 체크무늬: 칸마다 색이 깔끔하게 나뉘는지 확인"));
  clearAll();
  for (uint8_t y = 0; y < GRID; y++)
    for (uint8_t x = 0; x < GRID; x++)
      setTile(x, y, ((x + y) % 2) ? COL_BLUE : COL_RED);
  FastLED.show();
  delay(3000);

  Serial.println(F("[TEST] 2) (0,0)부터 한 칸씩: 왼쪽 위 → 오른쪽 순서로 켜지는지 확인"));
  for (uint8_t y = 0; y < GRID; y++) {
    for (uint8_t x = 0; x < GRID; x++) {
      clearAll();
      setTile(x, y, COL_GREEN);
      FastLED.show();
      Serial.print(F("  칸 (")); Serial.print(x); Serial.print(',');
      Serial.print(y); Serial.println(')');
      delay(400);
    }
  }

  Serial.println(F("[TEST] 3) 사용 안 하는 LED(맨 앞 + A와 B 사이)만 흰색"));
  clearAll();
  for (int i = 0; i < START_A; i++) leds[i] = COL_WHITE;
  for (int i = START_A + BLOCK_LEDS; i < START_B; i++) leds[i] = COL_WHITE;
  FastLED.show();
  delay(2000);

  clearAll();
  FastLED.show();
  Serial.println(F("[TEST] 끝. 명령 대기 중"));
}

void runRGB() {
  CRGB cols[3] = {COL_RED, COL_GREEN, COL_BLUE};
  const char* names[3] = {"RED", "GREEN", "BLUE"};
  for (int i = 0; i < 3; i++) {
    clearAll();
    for (uint8_t y = 0; y < GRID; y++)
      for (uint8_t x = 0; x < GRID; x++) setTile(x, y, cols[i]);
    FastLED.show();
    Serial.println(names[i]);
    delay(5000);
  }
  clearAll();
  FastLED.show();
}

// ===================== 시리얼 명령 =====================
char buf[24];
uint8_t len = 0;

void handleCommand(char* cmd) {
  if (cmd[0] == 'T' && cmd[1] == ',') {            // T,x,y,C
    int x = cmd[2] - '0';
    int y = cmd[4] - '0';
    char c = cmd[6];
    setTile(x, y, codeToColor(c));
  } else if (strcmp(cmd, "SHOW") == 0) {
    FastLED.show();
    Serial.println(F("OK"));
  } else if (strcmp(cmd, "CLEAR") == 0) {
    clearAll();
    FastLED.show();
    Serial.println(F("OK"));
  } else if (strcmp(cmd, "TEST") == 0) {
    runTest();
  } else if (strcmp(cmd, "RGB") == 0) {
    runRGB();
  } else {
    Serial.print(F("? ")); Serial.println(cmd);
  }
}

void setup() {
  Serial.begin(115200);
  FastLED.addLeds<WS2812B, PIN_DATA, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHT);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MA);

  Serial.print(F("전체 LED 수: ")); Serial.println(NUM_LEDS);
  if (TEST_ON_BOOT) runTest();
  else { clearAll(); FastLED.show(); }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      if (len > 0) handleCommand(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}
