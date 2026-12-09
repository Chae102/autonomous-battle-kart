/*
 * 바닥 LED 컨트롤러 - ESP32 Wi-Fi 버전 (6x6 맵, 스트립 2개를 한 줄로 연결)
 *
 * - 휴대폰 핫스팟에 접속해서 TCP 서버(포트 7777)를 열고 라즈베리파이의 명령을 받음
 * - 라즈베리파이에서는 floor-led.local:7777 (또는 시리얼 모니터에 찍힌 IP)로 접속
 * - USB 시리얼(115200)로도 같은 명령을 입력할 수 있어서 테스트에 편함
 *
 * [명령] 줄 끝 '\n'
 *   T,x,y,C   칸 (x,y) 색 지정. C = R / G / B / Y(노랑) / P(보라) / W(흰색) / X(끄기)
 *   SHOW      지정한 색을 실제로 표시 (응답: OK)
 *   F,x,y     피격 연출: 칸 (x,y) 빨강/흰색 3회 깜빡인 뒤 원래 색 복구 (응답: OK)
 *   CLEAR     전체 끄기 (응답: OK)
 *   TEST      배치 확인 테스트
 *   RGB       전체 빨강→초록→파랑 5초씩
 *
 * [보드 LED (G2)]  빠른 깜빡임 = Wi-Fi 연결 중 / 켜짐 = 라즈베리파이 접속됨 / 꺼짐 = 접속 대기
 */
#include <WiFi.h>
#include <ESPmDNS.h>
#include <FastLED.h>

// ===================== Wi-Fi 설정 =====================
// 핫스팟 이름·비밀번호는 같은 폴더의 secrets.h 에서 읽어 옴 (저장소에 올리지 않음)
//   처음 한 번: secrets.example.h 를 secrets.h 로 복사한 뒤 값을 채우세요
#include "secrets.h"                       // WIFI_SSID, WIFI_PASS
const char* HOSTNAME  = "floor-led";       // 라즈베리파이에서 floor-led.local 로 접속
const uint16_t TCP_PORT = 7777;

// ===================== 하드웨어 설정 =====================
#define PIN_DATA     16
#define PIN_BOARD_LED 2
#define BRIGHT       60
#define MAX_MA       5000        // 충전기 1개만 쓰면 2500
#define TEST_ON_BOOT false       // true면 켜질 때 20초 배치 테스트 (재부팅 시 복구가 늦어짐)

// ===================== 배치 설정 =====================
// 맨 앞 3개 꺼짐(4번째부터 켜짐), 칸당 12개, 줄이 바뀔 때마다 16개 꺼짐, ㄹ자 (1번째 줄 ←)
#define GRID           6
#define LEDS_PER_TILE  12
#define START_OFFSET   3     // 맨 앞 3개 끄고 4번째부터 켜짐
#define ROW_GAP        16    // 같은 스트립 안에서 줄이 바뀔 때 꺼두는 LED 수
#define STRIP_GAP      (49 + 3)   // 스트립 A 끝 49개 + 스트립 B 시작 3개 꺼짐
const bool FIRST_ROW_LEFT_TO_RIGHT = false;

#define NUM_LEDS  (START_OFFSET + GRID * GRID * LEDS_PER_TILE + 4 * ROW_GAP + STRIP_GAP)

int gapsBefore(uint8_t y) {
  return (y >= 3) ? (y - 1) * ROW_GAP + STRIP_GAP : y * ROW_GAP;
}

CRGB leds[NUM_LEDS];

const CRGB COL_RED   = CRGB(255, 0, 0);
const CRGB COL_GREEN = CRGB(0, 200, 0);
const CRGB COL_BLUE  = CRGB(0, 0, 255);
const CRGB COL_WHITE = CRGB(180, 180, 180);
const CRGB COL_YELLOW = CRGB(220, 160, 0);    // 노랑 (주황빛이면 초록값을 올리기)
const CRGB COL_PURPLE = CRGB(180, 0, 255);    // 보라 = 함정 칸

CRGB codeToColor(char c) {
  switch (c) {
    case 'R': return COL_RED;
    case 'G': return COL_GREEN;
    case 'B': return COL_BLUE;
    case 'Y': return COL_YELLOW;
    case 'P': return COL_PURPLE;
    case 'W': return COL_WHITE;
    default:  return CRGB::Black;
  }
}

// ===================== 좌표 → LED 번호 =====================
int tileStart(uint8_t x, uint8_t y) {
  if (x >= GRID || y >= GRID) return -1;
  bool l2r = (y % 2 == 0) ? FIRST_ROW_LEFT_TO_RIGHT : !FIRST_ROW_LEFT_TO_RIGHT;
  uint8_t col = l2r ? x : (GRID - 1 - x);
  return START_OFFSET + (y * GRID + col) * LEDS_PER_TILE + gapsBefore(y);
}

void setTile(uint8_t x, uint8_t y, CRGB color) {
  int first = tileStart(x, y);
  if (first < 0) return;
  for (int i = 0; i < LEDS_PER_TILE; i++) leds[first + i] = color;
}

void clearAll() { fill_solid(leds, NUM_LEDS, CRGB::Black); }

// 피격 연출: 빨강/흰색으로 3번 깜빡이고 원래 색으로 되돌림 (약 0.5초)
void flashTile(uint8_t x, uint8_t y) {
  int first = tileStart(x, y);
  if (first < 0) return;
  CRGB saved = leds[first];
  for (int k = 0; k < 6; k++) {
    setTile(x, y, (k % 2 == 0) ? COL_RED : COL_WHITE);
    FastLED.show();
    delay(80);
  }
  setTile(x, y, saved);
  FastLED.show();
}

// ===================== 테스트 =====================
void runTest() {
  Serial.println("[TEST] 1) 체크무늬");
  clearAll();
  for (uint8_t y = 0; y < GRID; y++)
    for (uint8_t x = 0; x < GRID; x++)
      setTile(x, y, ((x + y) % 2) ? COL_BLUE : COL_RED);
  FastLED.show();
  delay(3000);

  Serial.println("[TEST] 2) (0,0)부터 한 칸씩");
  for (uint8_t y = 0; y < GRID; y++)
    for (uint8_t x = 0; x < GRID; x++) {
      clearAll();
      setTile(x, y, COL_GREEN);
      FastLED.show();
      Serial.printf("  칸 (%d,%d)\n", x, y);
      delay(400);
    }

  Serial.println("[TEST] 3) 사용 안 하는 LED만 흰색");
  clearAll();
  for (int i = 0; i < START_OFFSET; i++) leds[i] = COL_WHITE;
  for (int y = 1; y < GRID; y++) {
    int gapStart = START_OFFSET + y * GRID * LEDS_PER_TILE + gapsBefore(y - 1);
    int gapLen = gapsBefore(y) - gapsBefore(y - 1);
    for (int i = 0; i < gapLen; i++) leds[gapStart + i] = COL_WHITE;
  }
  FastLED.show();
  delay(2000);

  clearAll();
  FastLED.show();
  Serial.println("[TEST] 끝");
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

// ===================== 명령 처리 =====================
// out: 응답을 보낼 곳 (Wi-Fi 클라이언트 또는 USB 시리얼)
void handleCommand(char* cmd, Print& out) {
  size_t len = strlen(cmd);
  if (cmd[0] == 'T' && len >= 7 && cmd[1] == ',' && cmd[3] == ',' && cmd[5] == ',') {   // T,x,y,C
    int x = cmd[2] - '0', y = cmd[4] - '0';
    if (x >= 0 && x < GRID && y >= 0 && y < GRID) setTile(x, y, codeToColor(cmd[6]));
  } else if (cmd[0] == 'F' && len >= 5 && cmd[1] == ',' && cmd[3] == ',') {            // F,x,y
    int x = cmd[2] - '0', y = cmd[4] - '0';
    if (x >= 0 && x < GRID && y >= 0 && y < GRID) flashTile(x, y);
    out.print("OK\n");
  } else if (strcmp(cmd, "SHOW") == 0) {
    FastLED.show();
    out.print("OK\n");
  } else if (strcmp(cmd, "CLEAR") == 0) {
    clearAll();
    FastLED.show();
    out.print("OK\n");
  } else if (strcmp(cmd, "TEST") == 0) {
    runTest();
    out.print("OK\n");
  } else if (strcmp(cmd, "RGB") == 0) {
    runRGB();
    out.print("OK\n");
  } else {
    out.print("? ");
    out.print(cmd);
    out.print("\n");
  }
}

struct LineReader {
  char buf[32];
  uint8_t len = 0;
  void feed(char c, Print& out) {
    if (c == '\r') return;
    if (c == '\n') {
      buf[len] = '\0';
      if (len > 0) handleCommand(buf, out);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
};

WiFiServer server(TCP_PORT);
WiFiClient client;
LineReader netReader, serialReader;

// ===================== Wi-Fi =====================
void connectWiFi() {
  Serial.printf("Wi-Fi 연결 중: %s\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);            // Wi-Fi 절전 끄기 (응답 지연·끊김 방지)
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long tryStart = millis();
  while (WiFi.status() != WL_CONNECTED) {
    digitalWrite(PIN_BOARD_LED, !digitalRead(PIN_BOARD_LED));
    delay(150);
    Serial.print('.');
    if (millis() - tryStart > 15000) {       // 15초 안에 안 되면 처음부터 다시 시도
      Serial.println("\n다시 시도 (핫스팟이 켜져 있는지 확인)");
      WiFi.disconnect(true);
      delay(500);
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      tryStart = millis();
    }
  }
  digitalWrite(PIN_BOARD_LED, LOW);
  Serial.println();
  Serial.print("연결됨! IP 주소: ");
  Serial.println(WiFi.localIP());
  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("floorled", "tcp", TCP_PORT);
    Serial.printf("이름으로 접속: %s.local:%d\n", HOSTNAME, TCP_PORT);
  }
  server.begin();
  server.setNoDelay(true);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BOARD_LED, OUTPUT);

  FastLED.addLeds<WS2812B, PIN_DATA, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHT);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MA);
  clearAll();
  FastLED.show();

  Serial.printf("전체 LED 수: %d\n", NUM_LEDS);
  if (TEST_ON_BOOT) runTest();
  connectWiFi();
}

void loop() {
  // Wi-Fi가 끊기면 다시 연결
  if (WiFi.status() != WL_CONNECTED) {
    if (client) client.stop();
    connectWiFi();
  }

  // 새 접속 받기 (새 접속이 오면 이전 접속은 끊음)
  WiFiClient incoming = server.available();
  if (incoming) {
    if (client && client.connected()) client.stop();
    client = incoming;
    client.setNoDelay(true);
    Serial.print("라즈베리파이 접속: ");
    Serial.println(client.remoteIP());
  }

  if (client && client.connected()) {
    digitalWrite(PIN_BOARD_LED, HIGH);
    while (client.available()) netReader.feed(client.read(), client);
  } else {
    digitalWrite(PIN_BOARD_LED, LOW);
  }

  while (Serial.available()) serialReader.feed(Serial.read(), Serial);
}
