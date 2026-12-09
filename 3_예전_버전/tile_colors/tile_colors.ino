/*
 * 칸마다 색 다르게 켜기 (6x6, 스트립 2개 연결, 칸당 LED 12개)
 * 배치 설정은 floor_led_wifi.ino 와 같아요.
 *
 * 순서대로 반복:
 *  1) 36칸이 전부 다른 색 (무지개를 36등분) - 5초
 *  2) 그 색들이 칸을 따라 천천히 흐름 - 약 8초
 *  3) 게임처럼 칸마다 빨강/초록/파랑 랜덤 - 1초마다 바뀜, 5번
 */
#include <FastLED.h>

// ===================== 하드웨어 =====================
#define PIN_DATA   16        // ESP32: 16  /  우노: 6
#define BRIGHT     60
#define MAX_MA     5000

// ===================== 배치 설정 =====================
#define GRID            6
#define ROWS_PER_STRIP  3
#define LEDS_PER_TILE   12
#define ROW_GAP         0
#define START_A         4
#define GAP_AB          4

const bool FROM_TOP[2]            = {true, true};
const bool FIRST_LEFT_TO_RIGHT[2] = {false, true};   // A: ← → ←   /  B: → ← →

#define BLOCK_LEDS  (ROWS_PER_STRIP * GRID * LEDS_PER_TILE + (ROWS_PER_STRIP - 1) * ROW_GAP)
#define START_B     (START_A + BLOCK_LEDS + GAP_AB)
#define NUM_LEDS    (START_B + BLOCK_LEDS)

CRGB leds[NUM_LEDS];

int tileStart(uint8_t x, uint8_t y) {
  if (x >= GRID || y >= GRID) return -1;
  uint8_t s = y / ROWS_PER_STRIP;
  uint8_t r = y % ROWS_PER_STRIP;
  if (!FROM_TOP[s]) r = ROWS_PER_STRIP - 1 - r;
  bool l2r = ((r % 2) == 0) ? FIRST_LEFT_TO_RIGHT[s] : !FIRST_LEFT_TO_RIGHT[s];
  uint8_t col = l2r ? x : (GRID - 1 - x);
  int base = (s == 0) ? START_A : START_B;
  return base + (r * GRID + col) * LEDS_PER_TILE + r * ROW_GAP;
}

void setTile(uint8_t x, uint8_t y, CRGB color) {
  int first = tileStart(x, y);
  if (first < 0) return;
  for (int i = 0; i < LEDS_PER_TILE; i++) leds[first + i] = color;
}

// 칸 번호 0~35 (왼쪽 위부터 오른쪽으로, 줄 단위)
uint8_t tileIndex(uint8_t x, uint8_t y) { return y * GRID + x; }

// 1) 36칸 전부 다른 색
void showDistinct(uint8_t shift) {
  for (uint8_t y = 0; y < GRID; y++)
    for (uint8_t x = 0; x < GRID; x++) {
      uint8_t hue = (tileIndex(x, y) * 256 / (GRID * GRID) + shift) & 0xFF;
      setTile(x, y, CHSV(hue, 255, 255));
    }
  FastLED.show();
}

// 3) 게임처럼 빨강/초록/파랑 랜덤
void showRandomRGB() {
  const CRGB palette[3] = {CRGB(255, 0, 0), CRGB(0, 200, 0), CRGB(0, 0, 255)};
  for (uint8_t y = 0; y < GRID; y++)
    for (uint8_t x = 0; x < GRID; x++)
      setTile(x, y, palette[random(3)]);
  FastLED.show();
}

void setup() {
  Serial.begin(115200);
  FastLED.addLeds<WS2812B, PIN_DATA, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHT);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MA);
  FastLED.clear(true);
  randomSeed(analogRead(0) ^ micros());
}

void loop() {
  Serial.println("1) 36칸 전부 다른 색");
  showDistinct(0);
  delay(5000);

  Serial.println("2) 색이 칸을 따라 흐름");
  for (int s = 0; s < 256; s += 2) {
    showDistinct(s);
    delay(60);
  }

  Serial.println("3) 빨강/초록/파랑 랜덤");
  for (int k = 0; k < 5; k++) {
    showRandomRGB();
    delay(1000);
  }
}
