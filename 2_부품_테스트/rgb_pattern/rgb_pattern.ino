/*
 * 6x6 바닥을 빨강/초록/파랑 배열로 켜기
 *
 * [배치]  한 줄로 이어진 LED
 *  - 맨 앞 3개 꺼짐 (4번째 LED부터 첫 칸)
 *  - 스트립 A 끝 49개 + 스트립 B 앞 3개 꺼짐 (B도 4번째 LED부터 켜짐)
 *  - 한 칸에 LED 12개, 한 줄(6칸) = 72개
 *  - 아래 줄로 넘어갈 때마다 16개 꺼짐
 *  - ㄹ자: 1번째 줄 ←, 2번째 줄 →, 3번째 줄 ←, ...
 *
 * [색 배열]  옆 칸, 위아래 칸이 항상 다른 색
 *        x=0 x=1 x=2 x=3 x=4 x=5
 *   y=0   R   G   B   R   G   B
 *   y=1   G   B   R   G   B   R
 *   y=2   B   R   G   B   R   G
 *   y=3   R   G   B   R   G   B
 *   y=4   G   B   R   G   B   R
 *   y=5   B   R   G   B   R   G
 */
#include <FastLED.h>

// ===================== 하드웨어 =====================
#define PIN_DATA   16        // ESP32: 16  /  우노: 6
#define BRIGHT     60        // 0~255
#define MAX_MA     5000      // 충전기 2개 합계 (1개면 2500)

// ===================== 배치 =====================
#define GRID           6
#define LEDS_PER_TILE  12
#define START_OFFSET   3     // 맨 앞에서 꺼두는 LED 수 (3개 끄고 4번째부터 켜짐)
#define ROW_GAP        16    // 같은 스트립 안에서 줄이 바뀔 때 꺼두는 LED 수
#define STRIP_GAP      (49 + 3)   // 스트립 A 끝 49개 + 스트립 B 시작 3개 꺼짐
const bool FIRST_ROW_LEFT_TO_RIGHT = false;   // 1번째 줄이 오른쪽→왼쪽

#define NUM_LEDS  (START_OFFSET + GRID * GRID * LEDS_PER_TILE + 4 * ROW_GAP + STRIP_GAP)

// y번째 줄 앞까지 꺼둔 LED 합계
int gapsBefore(uint8_t y) {
  return (y >= 3) ? (y - 1) * ROW_GAP + STRIP_GAP : y * ROW_GAP;
}

CRGB leds[NUM_LEDS];

const CRGB COLORS[3] = {
  CRGB(255, 0, 0),    // R
  CRGB(0, 200, 0),    // G
  CRGB(0, 0, 255)     // B
};

// 칸 (x,y)의 첫 번째 LED 번호
int tileStart(uint8_t x, uint8_t y) {
  bool l2r = (y % 2 == 0) ? FIRST_ROW_LEFT_TO_RIGHT : !FIRST_ROW_LEFT_TO_RIGHT;
  uint8_t col = l2r ? x : (GRID - 1 - x);
  return START_OFFSET + (y * GRID + col) * LEDS_PER_TILE + gapsBefore(y);
}

void setTile(uint8_t x, uint8_t y, CRGB color) {
  int first = tileStart(x, y);
  for (int i = 0; i < LEDS_PER_TILE; i++) leds[first + i] = color;
}

void setup() {
  FastLED.addLeds<WS2812B, PIN_DATA, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHT);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MA);

  fill_solid(leds, NUM_LEDS, CRGB::Black);          // 꺼둘 LED 포함 전체 끄기
  for (uint8_t y = 0; y < GRID; y++)
    for (uint8_t x = 0; x < GRID; x++)
      setTile(x, y, COLORS[(x + y) % 3]);
  FastLED.show();
}

void loop() {}
