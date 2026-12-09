LED 타일 카트 배틀 아레나 - 전체 코드
==================================================

[1_게임_최종]  ← 실제 게임에 쓰는 최종 코드
  game_cart/game_cart.ino           카트 펌웨어 (A/B 공통, Arduino 우노 + BOE 쉴드)
                                    ★ 업로드 전 CART = 'A' 또는 'B' 확인
  arena_server/arena_server.py      라즈베리파이 게임 서버 + 웹 화면 (http://<파이 IP>:8080)
                                    실행: python3 arena_server.py
                                    ★ arena_secrets.example.py → arena_secrets.py 복사 후 카트 블루투스 주소 입력
  floor_led_wifi/floor_led_wifi.ino ESP32 바닥 LED 컨트롤러 (ESP32 Dev Module)
                                    ★ secrets.example.h → secrets.h 복사 후 핫스팟 이름·비밀번호 입력

[비밀 값 관리]
  secrets.h, arena_secrets.py 는 .gitignore 에 등록되어 저장소에 올라가지 않아요.
  저장소에는 빈 값만 든 예시 파일(secrets.example.h, arena_secrets.example.py)만 있어요.

[2_부품_테스트]  ← 부품 점검·값 측정용
  move_test         한 칸 이동 / 회전 테스트 (테이프 후 이동 시간 맞추기)
  gyro_test         자이로(MPU6050) 방향·90도 회전 확인
  color_tape_test   컬러센서 테이프·타일 밝기 측정
  cds_test          조도 센서 (터널 감지) 확인
  cart_test         카트 부품 전체 점검
  line_motor_test   라인센서 + 모터 테스트
  rgb_pattern       바닥 LED 색 배치 확인 (우노)
  led_test_wifi     라즈베리파이 → ESP32 Wi-Fi LED 연결 테스트

[3_예전_버전]  ← 참고용 (지금은 쓰지 않음)
  cart_comm         초기 카트 통신 펌웨어
  floor_led         초기 바닥 LED (우노 USB 연결 버전)
  tile_colors       칸별 색 테스트 (예전 LED 배치)

[연결 구조]
  카트 A, B  ──블루투스(HC-06)──  라즈베리파이 서버  ──핫스팟 Wi-Fi(TCP 7777)──  ESP32 → 바닥 LED
                                        │
                                  노트북 브라우저 (웹 화면)

[주요 설정 위치]
  게임 시간       arena_server.py  GAME_SECONDS
  카트 주소       arena_secrets.py CART_BT_ADDR
  핫스팟 이름·비번 secrets.h        WIFI_SSID, WIFI_PASS
  ESP32 IP        arena_server.py  LED_HOST
  카트 직진 보정   game_cart.ino    TRIM_L_A/B, TRIM_R_A/B
  칸 중앙 정지     game_cart.ino    CENTER_A / CENTER_B

[출처 표시]
  코드 작성: AI (Anthropic Claude) + 팀원 수정 통합 + 현장 측정값 직접 조정
  사용 라이브러리: Servo, Wire, SoftwareSerial (Arduino), FastLED, WiFi/ESPmDNS (ESP32)
