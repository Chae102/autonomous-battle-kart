#!/usr/bin/env python3
"""ESP32 바닥 LED Wi-Fi 연결 테스트 (라즈베리파이에서 실행)
   python3 led_test_wifi.py              → floor-led.local 로 접속
   python3 led_test_wifi.py 192.168.43.5 → IP로 접속
"""
import socket, sys, time, random

HOST = sys.argv[1] if len(sys.argv) > 1 else 'floor-led.local'
PORT = 7777

print(f'{HOST}:{PORT} 접속 중...')
s = socket.create_connection((HOST, PORT), timeout=5)
s.settimeout(3)
print('연결됨!')

def send(line):
    s.sendall((line + '\n').encode())

def show():
    send('SHOW')
    reply = b''
    while not reply.endswith(b'\n'):
        reply += s.recv(1)
    return reply.decode().strip()

# 1) 전체 랜덤 색
for y in range(6):
    for x in range(6):
        send(f'T,{x},{y},{random.choice("RGB")}')
t = time.time()
print('응답:', show(), f'({(time.time() - t) * 1000:.0f} ms)')
time.sleep(2)

# 2) 한 칸씩 끄기
for y in range(6):
    for x in range(6):
        send(f'T,{x},{y},X')
        show()
        time.sleep(0.08)

print('테스트 끝')
s.close()
