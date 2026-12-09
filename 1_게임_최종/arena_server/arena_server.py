#!/usr/bin/env python3
"""
아레나 게임 서버 (라즈베리파이) - 통합본
- 카트 A, B (HC-06) 블루투스 동시 통신 + 송신 큐(카트 수신 버퍼 넘침 방지) + 15초 무응답이면 재연결
- 6x6 맵 관리 (시작 칸은 흰색 0점, 22칸 소멸하면 리셋)
- 카트가 새 칸에 도착(POS)하면 서버가 바로 그 칸을 획득 처리 → 지나간 칸은 모두 점수 + LED 꺼짐
  (흰색 시작 칸도 카트가 떠나면 꺼짐)
- 칸 예약(MOVE): 상대가 있거나 가고 있는 칸으로는 출발 못 하게 해서 충돌 방지
- 공격은 좌표로 판정: 바라보는 방향 직선 2칸 안에 상대가 있으면 명중 (터널 좌·우 벽을 지나는 공격은 막힘)
  명중하면 맞은 칸 바닥 LED가 빨강/흰색으로 깜빡임 (F,x,y)
- ESP32 바닥 LED는 별도 스레드에서 묶어서 전송 (LED가 느려도 게임이 멈추지 않음)
- 웹 화면: 노트북 브라우저에서  http://<라즈베리파이 IP>:8080   (같은 핫스팟에 연결)
          맵 / 점수 / 남은 시간 / 카트 위치 / 연결 상태 / 로그 + 시작·정지·맵 리셋 버튼

실행:  python3 arena_server.py
콘솔 명령:
  start / stop / state / reset / quit
  A HIT            카트 A에 임의 메시지 보내기 (예: B PING, A STOP, A RESUME)
"""
import collections
import json
import queue
import random
import socket
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

# ===================== 설정 =====================
# 카트 HC-06 블루투스 주소는 같은 폴더의 arena_secrets.py 에서 읽어 옴 (저장소에 올리지 않음)
#   처음 한 번: arena_secrets.example.py 를 arena_secrets.py 로 복사한 뒤 주소를 채우세요
try:
    from arena_secrets import CART_BT_ADDR
except ImportError:
    print('arena_secrets.py 가 없어요. arena_secrets.example.py 를 복사해서 카트 주소를 넣으세요.')
    CART_BT_ADDR = {'A': 'XX:XX:XX:XX:XX:XX', 'B': 'XX:XX:XX:XX:XX:XX'}
CARTS = {
    'A': CART_BT_ADDR['A'],     # 카트 A HC-06
    'B': CART_BT_ADDR['B'],     # 카트 B HC-06
}
# 바닥 LED 연결 방식 (둘 중 하나만 설정, 안 쓰면 둘 다 None)
LED_PORT = None                 # USB 연결: '/dev/ttyUSB0' (ESP32) 또는 '/dev/ttyACM0'
LED_HOST = '172.20.10.6'        # Wi-Fi 연결: ESP32 IP (바뀌면 ESP32 시리얼 모니터에서 확인)
LED_TCP_PORT = 7777

GRID = 6                        # 6x6 맵
RESET_THRESHOLD = 22            # 이만큼 타일이 소멸하면 맵 리셋
STUN_SEC = 4.0                  # 일반 스턴 시간 (초)  (공격·함정)
GAME_SECONDS = 40               # 게임 시간 (초)
KEEP_GAP = True                 # 두 카트 사이를 항상 한 칸 이상 띄움 (상대 칸·그 바로 옆 칸으로는 이동 금지 → 충돌 방지)
ATTACK_RANGE = 2                # 직선 공격 사거리 (칸 수, 카트와 일치)

# 터널 (킬존): 위·아래(N/S)로만 통과, 좌·우(E/W)는 벽
#   (4,0) ↔ (4,1) ↔ (4,2),   (1,3) ↔ (1,4) ↔ (1,5)
#   벽을 지나는 공격(터널 옆에서 쏘거나 터널 안에서 옆으로 쏘기)은 막힘
TUNNELS = {(4, 1), (1, 4)}
START_POS = {'A': (0, 0, 'E'), 'B': (5, 5, 'W')}
TUNNEL_MULT = 2                 # 터널 칸 점수 배수
TUNNEL_STUN_SEC = 6.0           # 터널 피격 시 스턴 시간
TUNNEL_PENALTY = 3              # 터널 피격 시 추가 감점
WINNER_COLOR = {'A': 'B', 'B': 'R', None: 'Y'}
WEB_PORT = 8080                 # 웹 화면 포트 (http://<파이 IP>:8080)
PING_SEC = 5.0
BT_TIMEOUT_SEC = 15.0
RECONNECT_SEC = 3.0

HEADINGS = {'N': (0, -1), 'E': (1, 0), 'S': (0, 1), 'W': (-1, 0)}
TRAP = -2
POINT_COLOR = {1: 'B', 2: 'G', 3: 'Y', 5: 'R', TRAP: 'P'}
POINT_WEIGHTS = {1: 40, 2: 30, 3: 17, 5: 10, TRAP: 3}
MAX_TRAPS = 2

ATTACK_BONUS = 2
HIT_PENALTY = 0

_print_lock = threading.Lock()
BT_CONNECT_LOCK = threading.Lock()

LOG_LINES = collections.deque(maxlen=300)   # 웹 화면에 보여줄 최근 로그
_log_seq = 0


def log(*args):
    global _log_seq
    line = ' '.join(str(a) for a in args)
    with _print_lock:
        ts = time.strftime('%H:%M:%S')
        print(ts, line, flush=True)
        _log_seq += 1
        LOG_LINES.append((_log_seq, ts, line))

# ===================== 카트 블루투스 링크 =====================
class CartLink:
    """수신 타임아웃 감지 + 전용 TX 큐 페이싱(SoftwareSerial 64B 오버플로우 방지)"""

    def __init__(self, cart_id, mac, on_line):
        self.cart_id = cart_id
        self.mac = mac
        self.on_line = on_line
        self.sock = None
        self.lock = threading.Lock()
        self.tx_queue = queue.Queue()
        self.last_rx = 0.0
        threading.Thread(target=self._tx_loop, daemon=True).start()

    @property
    def connected(self):
        return self.sock is not None

    def _clear_tx_queue(self):
        while not self.tx_queue.empty():
            try:
                self.tx_queue.get_nowait()
            except queue.Empty:
                break

    def _close_sock(self):
        with self.lock:
            if self.sock:
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None

    def run(self):
        if 'XX' in self.mac.upper() or not self.mac:
            log(f'[{self.cart_id}] 주소가 설정되지 않아 연결하지 않음')
            return
        fails = 0
        while True:
            try:
                s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM,
                                  socket.BTPROTO_RFCOMM)
                with BT_CONNECT_LOCK:
                    s.connect((self.mac, 1))
                    time.sleep(0.5)
                s.settimeout(BT_TIMEOUT_SEC)
                self._clear_tx_queue()
                with self.lock:
                    self.sock = s
                self.last_rx = time.time()
                log(f'[{self.cart_id}] 연결됨')
                self.on_line(self.cart_id, f'{self.cart_id},CONNECTED')
                fails = 0
                self._read_loop(s)
            except OSError as e:
                fails += 1
                log(f'[{self.cart_id}] 연결 실패/끊김: {e}')
            finally:
                self._close_sock()
                self._clear_tx_queue()
            time.sleep(min(RECONNECT_SEC * (2 ** min(fails, 3)), 20))

    def _read_loop(self, s):
        buf = b''
        while True:
            data = s.recv(128)
            if not data:
                raise OSError('상대가 연결을 끊음')
            self.last_rx = time.time()
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.decode(errors='ignore')
                text = ''.join(ch for ch in text if 32 <= ord(ch) < 127).strip()
                start = text.find(f'{self.cart_id},')
                if start > 0:
                    text = text[start:]
                if text:
                    self.on_line(self.cart_id, text)

    def _tx_loop(self):
        while True:
            msg = self.tx_queue.get()
            with self.lock:
                s = self.sock
            if not s:
                continue
            try:
                s.sendall((msg + '\n').encode())
            except OSError as e:
                log(f'[{self.cart_id}] 송신 실패: {e}')
                self._close_sock()
                continue
            if len(msg) > 20:
                time.sleep(0.06)
            elif not self.tx_queue.empty():
                time.sleep(0.02)

    def send(self, msg):
        if not self.connected:
            return False
        self.tx_queue.put(msg)
        return True

# ===================== 바닥 LED 링크 (비동기 워커 + 일괄 전송 + 피격 점멸) =====================
class LedLink:
    """USB 시리얼 또는 Wi-Fi TCP로 ESP32에 LED 명령을 비동기 일괄 전송"""

    def __init__(self, port=None, host=None, tcp_port=7777):
        self.ser = None
        self.sock = None
        self.port = port
        self.host = host
        self.tcp_port = tcp_port
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.state = {}          # 전체 현재 칸 색 {(x, y): color}
        self.changed = set()     # 미전송 변경 칸
        self.flashes = []        # 피격 점멸 요청 [(x, y), ...]
        self.need_show = False
        self.last_fail = 0.0

        if port:
            try:
                import serial
                self.ser = serial.Serial(port, 115200, timeout=1)
                time.sleep(2)
                self.ser.reset_input_buffer()
                log(f'[LED] USB {port} 연결됨')
            except Exception as e:
                log(f'[LED] USB 연결 실패 ({e}) → LED 없이 진행')

        if self.ser is not None or self.host is not None:
            threading.Thread(target=self._worker, daemon=True).start()

    @property
    def enabled(self):
        return self.ser is not None or self.host is not None

    @staticmethod
    def _build_batch(keys, snapshot):
        lines = [f'T,{x},{y},{snapshot[(x, y)]}\n' for (x, y) in sorted(keys) if (x, y) in snapshot]
        lines.append('SHOW\n')
        return ''.join(lines).encode()

    def _connect_wifi(self):
        if time.time() - self.last_fail < 5.0:
            return False
        try:
            s = socket.create_connection((self.host, self.tcp_port), timeout=3)
            s.settimeout(2.5)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock = s
            log(f'[LED] Wi-Fi {self.host}:{self.tcp_port} 연결됨')
            with self.lock:
                snapshot = dict(self.state)
                self.changed.clear()
                self.need_show = False
            if snapshot:
                s.sendall(self._build_batch(snapshot.keys(), snapshot))
                self._read_line(s)
                log('[LED] 바닥 색 복구 완료')
            return True
        except OSError as e:
            log(f'[LED] Wi-Fi 연결 실패 ({e})')
            self._close_wifi()
            self.last_fail = time.time()
            return False

    def _close_wifi(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    @staticmethod
    def _read_line(s):
        buf = b''
        while not buf.endswith(b'\n'):
            ch = s.recv(1)
            if not ch:
                raise OSError('ESP32가 연결을 끊음')
            buf += ch
        return buf

    def _worker(self):
        while True:
            with self.cond:
                if not self.need_show and not self.flashes:
                    self.cond.wait(timeout=5.0)
                keys = set(self.changed)
                snapshot = dict(self.state)
                do_show = self.need_show
                flashes = list(self.flashes)
                if do_show:
                    self.changed.clear()
                    self.need_show = False
                self.flashes.clear()

            if self.ser:
                try:
                    if do_show:
                        self.ser.write(self._build_batch(keys, snapshot))
                        self.ser.readline()
                    for (fx, fy) in flashes:
                        self.ser.write(f'F,{fx},{fy}\n'.encode())
                        self.ser.readline()
                except Exception as e:
                    log(f'[LED] USB 송신 실패: {e}')
                continue

            if not self.host:
                continue

            if self.sock is None:
                if not self._connect_wifi():
                    continue

            try:
                if do_show:
                    self.sock.sendall(self._build_batch(keys, snapshot))
                    self._read_line(self.sock)
                for (fx, fy) in flashes:
                    self.sock.sendall(f'F,{fx},{fy}\n'.encode())
                    self._read_line(self.sock)
            except OSError as e:
                log(f'[LED] 송신 실패 ({e}) → 재연결 대기')
                self._close_wifi()
                self.last_fail = time.time()
                if do_show:
                    with self.lock:
                        self.changed.update(keys)
                        self.need_show = True

    def tile(self, x, y, color):
        with self.lock:
            self.state[(x, y)] = color
            self.changed.add((x, y))

    def show(self):
        with self.cond:
            self.need_show = True
            self.cond.notify()

    def flash(self, x, y):
        """논블로킹: 피격 위치 바닥 LED 점멸 예약"""
        with self.cond:
            self.flashes.append((x, y))
            self.cond.notify()

# ===================== 게임 로직 =====================
class Game:
    def __init__(self, send, led):
        self.send = send
        self.led = led
        self.lock = threading.Lock()
        self.pos = {'A': None, 'B': None}
        self.head = {'A': 'N', 'B': 'N'}
        self.score = {'A': 0, 'B': 0}
        self.stun_until = {'A': 0.0, 'B': 0.0}
        self.last_sync = {'A': 0.0, 'B': 0.0}
        self.target = {'A': None, 'B': None}    # 이동 중인 카트가 예약한 칸
        self.tiles = [[0] * GRID for _ in range(GRID)]
        self.consumed = 0
        self.running = False
        self.end_time = 0.0
        self.last_announce = None
        self.new_map(show=False)
        self.whiten_starts()        # 켜자마자 시작 칸이 흰색 → 카트 놓을 자리 확인
        self.led.show()

    # ---- 맵 ----
    def new_map(self, show=True):
        traps = 0
        for y in range(GRID):
            for x in range(GRID):
                if (x, y) in TUNNELS:
                    # 터널에는 함정을 두지 않음 (점수는 일반 칸과 같은 확률)
                    pos_pts = [p for p in POINT_WEIGHTS if p > 0]
                    pts = random.choices(pos_pts, weights=[POINT_WEIGHTS[p] for p in pos_pts])[0]
                else:
                    while True:
                        pts = random.choices(list(POINT_WEIGHTS),
                                             weights=list(POINT_WEIGHTS.values()))[0]
                        if pts != TRAP or traps < MAX_TRAPS:
                            break
                    traps += (pts == TRAP)
                self.tiles[y][x] = pts
                self.led.tile(x, y, POINT_COLOR[pts])
        if show:
            self.led.show()
        self.consumed = 0
        log('[MAP] 새 맵 생성')

    def whiten_starts(self):
        """두 시작 칸을 흰색 + 0점으로 (게임 시작 때만. 리셋 맵은 전부 랜덤)"""
        for (x, y, h) in START_POS.values():
            self.tiles[y][x] = 0
            self.led.tile(x, y, 'W')

    def reset_map(self):
        self.new_map(show=False)
        self.broadcast('RESET')
        if not self.running:
            self.led.show()
            self.broadcast(self.map_msg())
            return
        for cid in ('A', 'B'):
            p = self.pos[cid]
            if not p:
                continue
            x, y = p
            pts = self.tiles[y][x]
            if pts == 0:
                continue
            self.tiles[y][x] = 0
            self.consumed += 1
            if pts > 0 and (x, y) in TUNNELS:
                pts *= TUNNEL_MULT
            self.score[cid] = max(0, self.score[cid] + pts)
            self.led.tile(x, y, 'X')
            if pts == TRAP:
                self.stun_until[cid] = time.time() + STUN_SEC
                log(f'[{cid}] 리셋 함정! 서 있던 칸 ({x},{y}) {pts}점 + 스턴')
                self.send(cid, 'TRAP')
                self.send(cid, f'HIT,{int(STUN_SEC * 1000)}')
            else:
                log(f'[{cid}] 리셋 보너스: 서 있던 칸 ({x},{y}) +{pts}점')
                self.send(cid, f'OK,TILE,{pts}')
        self.led.show()
        log(f'[MAP] 리셋 완료 → {self.score_msg()}')
        self.broadcast(self.map_msg())

    def map_msg(self):
        def ch(v):
            return 'T' if v == TRAP else str(v)
        return 'MAP,' + ''.join(ch(self.tiles[y][x]) for y in range(GRID) for x in range(GRID))

    def send_opp(self, cid):
        """cid 카트에게 상대 위치를 알려줌. 상대가 이동 중이면 가는 칸도: OPP,x,y,H,M,tx,ty"""
        o = self.other(cid)
        if self.pos[o]:
            x, y = self.pos[o]
            t = self.target[o]
            if t:
                self.send(cid, f'OPP,{x},{y},{self.head[o]},M,{t[0]},{t[1]}')
            else:
                self.send(cid, f'OPP,{x},{y},{self.head[o]}')

    # ---- 게임 시작 / 종료 ----
    def start(self):
        self.score = {'A': 0, 'B': 0}
        self.stun_until = {'A': 0.0, 'B': 0.0}
        for cid, (x, y, h) in START_POS.items():
            self.pos[cid] = (x, y)
            self.head[cid] = h
        self.target = {'A': None, 'B': None}
        self.new_map(show=False)
        self.whiten_starts()        # 시작 칸은 흰색 0점
        self.led.show()

        m = self.map_msg()
        for cid, (x, y, h) in START_POS.items():
            self.send(cid, f'INIT,{x},{y},{h}')
            self.send(cid, m)
            self.send_opp(cid)
        self.running = True
        self.end_time = time.time() + GAME_SECONDS
        self.last_announce = None
        log(f'[GAME] 시작! {GAME_SECONDS}초  {self.score_msg()}')
        self.broadcast('START')
        self.broadcast('RESUME')

    def remaining(self):
        return max(0, int(self.end_time - time.time())) if self.running else 0

    def tick(self):
        if not self.running:
            return
        left = self.remaining()
        if left <= 0:
            self.finish()
            return
        if left != self.last_announce and (left % 30 == 0 or left <= 10):
            self.last_announce = left
            log(f'[GAME] 남은 시간 {left}초  {self.score_msg()}')

    def finish(self):
        self.running = False
        a, b = self.score['A'], self.score['B']
        winner = 'A' if a > b else 'B' if b > a else None
        log(f'[GAME] 종료!  A {a} : {b} B  →  ' + (f'카트 {winner} 승리' if winner else '무승부'))
        self.broadcast('STOP')
        self.broadcast(f'END,{a},{b},{winner or "DRAW"}')
        color = WINNER_COLOR[winner]
        for y in range(GRID):
            for x in range(GRID):
                self.led.tile(x, y, color)
        self.led.show()

    # ---- 유틸 ----
    @staticmethod
    def other(cid):
        return 'B' if cid == 'A' else 'A'

    def is_stunned(self, cid):
        return time.time() < self.stun_until[cid]

    def broadcast(self, msg):
        for cid in ('A', 'B'):
            self.send(cid, msg)

    def score_msg(self):
        return f"SCORE,{self.score['A']},{self.score['B']}"

    # ---- 메시지 처리 ----
    def handle(self, cid, line):
        parts = line.split(',')
        if len(parts) < 2 or parts[0] != cid:
            log(f'[{cid}] 알 수 없는 형식: {line}')
            return
        cmd, args = parts[1], parts[2:]
        if cmd != 'PONG':
            log(f'[{cid}] ← {line}')
        with self.lock:
            try:
                if cmd in ('HELLO', 'CONNECTED'):
                    now = time.time()
                    if now - self.last_sync[cid] < 1.5:
                        return
                    self.last_sync[cid] = now
                    self.target[cid] = None
                    self.send(cid, 'WELCOME')
                    if self.pos[cid]:
                        x, y = self.pos[cid]
                        self.send(cid, f'INIT,{x},{y},{self.head[cid]}')
                    self.send(cid, self.map_msg())
                    self.send_opp(cid)
                    if self.running:
                        self.send(cid, 'START')
                elif cmd == 'POS':
                    self.on_pos(cid, args)
                elif cmd == 'MOVE':
                    self.on_move(cid, args)
                elif cmd == 'TILE':
                    self.on_tile(cid, args)
                elif cmd == 'ATK':
                    self.on_attack(cid)
                elif cmd == 'BUMP':
                    log(f'[{cid}] 물리적 충돌 감지')
                elif cmd == 'RECOVER':
                    log(f'[{cid}] 스턴 해제')
                    if self.running and self.pos[cid]:       # 맞은 상태로 도착했던 칸은 스턴이 끝난 뒤 획득
                        self.claim(cid, *self.pos[cid])
                elif cmd == 'PONG':
                    pass
                else:
                    log(f'[{cid}] 처리하지 않는 명령: {cmd}')
            except (ValueError, IndexError) as e:
                log(f'[{cid}] 잘못된 값 ({e}): {line}')

    def on_pos(self, cid, args):
        x, y, h = int(args[0]), int(args[1]), args[2].upper()
        if not (0 <= x < GRID and 0 <= y < GRID) or h not in HEADINGS:
            raise ValueError('좌표/방향 범위 밖')
        prev = self.pos[cid]
        self.pos[cid] = (x, y)
        self.head[cid] = h
        if self.target[cid] == (x, y):      # 예약한 칸에 도착 → 예약 해제
            self.target[cid] = None
        elif self.target[cid] and prev == (x, y):
            self.target[cid] = None         # 제자리 POS = 출발 취소 (예약 해제)
        self.send_opp(self.other(cid))
        if self.running and prev != (x, y):
            # 떠난 칸이 흰색 시작 칸이면 끄기 (지나간 자리는 모두 꺼짐)
            if prev and self.tiles[prev[1]][prev[0]] == 0 and self.led.state.get(prev) == 'W':
                self.led.tile(prev[0], prev[1], 'X')
                self.led.show()
            # 새 칸에 도착하면 서버가 바로 획득 처리 (카트가 따로 요청하지 않아도 됨)
            # 단, 맞아서 스턴 중이면 스턴이 끝난 뒤(RECOVER) 획득
            if self.is_stunned(cid):
                log(f'[{cid}] 스턴 중 도착 ({x},{y}) → 스턴이 끝나면 획득')
            else:
                self.claim(cid, x, y)

    def on_move(self, cid, args):
        """카트가 출발 전에 다음 칸을 예약. 상대가 있거나 가는 중인 칸이면 거절"""
        x, y = int(args[0]), int(args[1])
        o = self.other(cid)
        if not self.running:
            self.send(cid, 'NO,MOVE')
            return
        def near(p):
            if p is None:
                return False
            d = abs(p[0] - x) + abs(p[1] - y)
            return d <= (1 if KEEP_GAP else 0)
        if near(self.pos[o]) or near(self.target[o]):
            log(f'[{cid}] 칸 ({x},{y}) 예약 거절: 상대 {o}가 그 칸이나 바로 옆에 있거나 가는 중')
            self.send(cid, 'NO,MOVE')
            return
        self.target[cid] = (x, y)
        self.send(cid, 'GO')
        self.send_opp(o)                    # 상대 카트에게 "이동 중"을 알림 (이동 중엔 공격 안 하게)

    def on_tile(self, cid, args):
        """(예전 카트용) 카트가 직접 TILE을 보낸 경우. 지금은 도착(POS) 때 자동 획득"""
        x, y = int(args[0]), int(args[1])
        reason = None
        if not self.running:
            reason = '게임 중이 아님 (start 로 시작)'
        elif self.pos[cid] != (x, y):
            reason = f'보고된 위치 {self.pos[cid]} 와 다름'
        elif not (0 <= x < GRID and 0 <= y < GRID) or self.tiles[y][x] == 0:
            reason = '꺼진 타일'
        if reason:
            log(f'[{cid}] 타일 ({x},{y}) 거부: {reason}')
            self.send(cid, 'NO,TILE')
            return

        self.claim(cid, x, y)

    def claim(self, cid, x, y):
        """카트가 도착한 칸 획득: 점수 더하고 LED 끄기. 함정이면 감점 + 스턴"""
        pts = self.tiles[y][x]
        if pts == 0:
            return                          # 이미 꺼진 칸 / 시작 칸
        self.tiles[y][x] = 0
        self.consumed += 1
        if pts > 0 and (x, y) in TUNNELS:
            pts *= TUNNEL_MULT
            log(f'[{cid}] 터널 칸! 점수 {TUNNEL_MULT}배')
        self.score[cid] = max(0, self.score[cid] + pts)
        self.led.tile(x, y, 'X')
        self.led.show()
        self.broadcast(f'OFF,{x},{y}')
        if pts == TRAP:
            self.stun_until[cid] = time.time() + STUN_SEC
            log(f'[{cid}] 함정 ({x},{y}) {pts}점 + 스턴 → {self.score_msg()}')
            self.send(cid, 'TRAP')
            self.send(cid, f'HIT,{int(STUN_SEC * 1000)}')
        else:
            log(f'[{cid}] 타일 ({x},{y}) +{pts}점 → {self.score_msg()}')
            self.send(cid, f'OK,TILE,{pts}')

        if self.consumed >= RESET_THRESHOLD:
            self.reset_map()

    def on_attack(self, cid):
        target = self.other(cid)
        if not self.running:
            log(f'[{cid}] 공격 무시 (게임 중이 아님)')
            self.send(cid, 'NO,ATK')
            self.send(cid, 'RESUME')
            return
        if self.is_stunned(cid):
            log(f'[{cid}] 공격 무시 (스턴 중)')
            self.send(cid, 'NO,ATK')
            self.send(cid, 'RESUME')
            return
        if self.pos[cid] is None or self.pos[target] is None:
            log(f'[{cid}] 공격 판정 불가 (위치 정보 없음)')
            self.send(cid, 'NO,ATK')
            self.send(cid, 'RESUME')
            return

        dx, dy = HEADINGS[self.head[cid]]
        cx, cy = self.pos[cid]
        hit_pos = None
        blocked_wall = False
        for _ in range(ATTACK_RANGE):
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < GRID and 0 <= ny < GRID):
                break
            if dx != 0 and ((nx, ny) in TUNNELS or (cx, cy) in TUNNELS):   # 터널 좌·우 벽
                blocked_wall = True
                break
            if (nx, ny) == self.pos[target]:
                hit_pos = (nx, ny)
                break
            cx, cy = nx, ny

        if hit_pos and self.target[target]:
            # 상대가 이미 그 칸을 떠나 이동 중 → 허공 공격이 되지 않게 빗나감 처리
            log(f'[{cid}] 공격 빗나감: {target}가 이동 중')
            self.send(cid, 'NO,ATK')
            self.send(cid, 'RESUME')
            return
        if hit_pos and not self.is_stunned(target):
            in_tunnel = hit_pos in TUNNELS
            stun = TUNNEL_STUN_SEC if in_tunnel else STUN_SEC
            penalty = HIT_PENALTY + (TUNNEL_PENALTY if in_tunnel else 0)
            self.stun_until[target] = time.time() + stun
            self.score[cid] += ATTACK_BONUS
            self.score[target] = max(0, self.score[target] - penalty)
            log(f'[{cid}] 공격 성공! {target} 피격 ({hit_pos}) '
                + ('[터널 킬존!] ' if in_tunnel else '')
                + f'+{ATTACK_BONUS}점 → {self.score_msg()}')
            self.send(target, f'HIT,{int(stun * 1000)}')
            self.send(cid, 'OK,ATK')
            self.send(cid, 'RESUME')
            self.led.flash(hit_pos[0], hit_pos[1])   # 피격 위치 바닥 LED 빨강/흰색 점멸
        else:
            why = '터널 벽' if blocked_wall else ('상대 이미 스턴' if hit_pos else '벽/빗나감')
            log(f'[{cid}] 공격 빗나감 ({target} 위치 {self.pos[target]}) → {why}, 계속 진행')
            self.send(cid, 'NO,ATK')
            self.send(cid, 'RESUME')

    def snapshot(self):
        """웹 화면용 현재 상태 (game.lock 안에서 호출)"""
        now = time.time()
        return {
            'grid': GRID,
            'tiles': self.tiles,
            'colors': [[self.led.state.get((x, y), 'X') for x in range(GRID)] for y in range(GRID)],
            'tunnels': [list(t) for t in TUNNELS],
            'pos': {c: (list(p) if p else None) for c, p in self.pos.items()},
            'head': self.head,
            'score': self.score,
            'stun': {c: max(0.0, round(self.stun_until[c] - now, 1)) for c in ('A', 'B')},
            'running': self.running,
            'remaining': self.remaining(),
            'game_seconds': GAME_SECONDS,
            'consumed': self.consumed,
            'target': {c: (list(t) if t else None) for c, t in self.target.items()},
            'reset_threshold': RESET_THRESHOLD,
        }

    def state_text(self):
        rows = []
        for y in range(GRID):
            row = ''
            for x in range(GRID):
                if self.pos['A'] == (x, y):
                    row += ' A' + self.head['A']
                elif self.pos['B'] == (x, y):
                    row += ' B' + self.head['B']
                else:
                    v = self.tiles[y][x]
                    mark = 'T' if v == TRAP else str(v or '.')
                    row += f'[{mark}]' if (x, y) in TUNNELS else f' {mark} '
            rows.append(row)
        rows.append(f"{self.score_msg()}  소멸 {self.consumed}/{RESET_THRESHOLD}  "
                    + (f"남은 시간 {self.remaining()}초" if self.running else "게임 대기 중 (start)"))
        return '\n'.join(rows)

# ===================== 웹 화면 =====================
def start_web(game, links, led):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):           # 요청마다 콘솔에 찍히지 않게
            pass

        def _send(self, code, body, ctype):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self._send(200, WEB_PAGE, 'text/html; charset=utf-8')
            elif self.path.startswith('/api/state'):
                since = 0
                if 'since=' in self.path:
                    try:
                        since = int(self.path.split('since=')[1].split('&')[0])
                    except ValueError:
                        since = 0
                with game.lock:
                    st = game.snapshot()
                st['links'] = {c: l.connected for c, l in links.items()}
                st['led'] = (led.ser is not None or led.sock is not None) if led.enabled else None
                with _print_lock:
                    st['log'] = [list(x) for x in LOG_LINES if x[0] > since][-150:]
                self._send(200, json.dumps(st), 'application/json')
            else:
                self._send(404, 'not found', 'text/plain')

        def do_POST(self):
            if self.path != '/api/cmd':
                self._send(404, 'not found', 'text/plain')
                return
            try:
                n = int(self.headers.get('Content-Length', 0))
                cmd = json.loads(self.rfile.read(n) or b'{}').get('cmd')
            except (ValueError, json.JSONDecodeError):
                cmd = None
            if cmd == 'start':
                log('[WEB] start')
                with game.lock:
                    game.start()
            elif cmd == 'stop':
                log('[WEB] stop')
                with game.lock:
                    if game.running:
                        game.finish()
            elif cmd == 'reset':
                log('[WEB] reset')
                with game.lock:
                    game.reset_map()
            else:
                self._send(400, json.dumps({'ok': False}), 'application/json')
                return
            self._send(200, json.dumps({'ok': True}), 'application/json')

    try:
        srv = ThreadingHTTPServer(('0.0.0.0', WEB_PORT), Handler)
    except OSError as e:
        log(f'[WEB] 웹 화면을 열 수 없음 ({e})')
        return
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    log(f'[WEB] 웹 화면: http://<라즈베리파이 IP>:{WEB_PORT}   (IP 확인: hostname -I)')


# ===================== 메인 =====================
def main():
    led = LedLink(LED_PORT, LED_HOST, LED_TCP_PORT)
    links = {}

    def send(cid, msg):
        link = links.get(cid)
        if link and link.send(msg) and msg != 'PING':
            log(f'[{cid}] → {msg}')

    game = Game(send, led)
    for cid, mac in CARTS.items():
        links[cid] = CartLink(cid, mac, game.handle)
        threading.Thread(target=links[cid].run, daemon=True).start()

    def heartbeat():
        while True:
            time.sleep(PING_SEC)
            for cid, link in links.items():
                if link.connected:
                    link.send('PING')

    threading.Thread(target=heartbeat, daemon=True).start()

    def game_clock():
        while True:
            time.sleep(1)
            with game.lock:
                game.tick()

    threading.Thread(target=game_clock, daemon=True).start()
    start_web(game, links, led)

    log('서버 시작. 명령: start / stop / state / A HIT / reset / quit   (웹 화면은 위 [WEB] 주소)')
    while True:
        try:
            line = input().strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        if line == 'quit':
            break
        elif line == 'state':
            with game.lock:
                print(game.state_text())
            for cid, link in links.items():
                print(f'  카트 {cid}: {"연결됨" if link.connected else "끊김"}')
        elif line == 'start':
            with game.lock:
                game.start()
        elif line == 'stop':
            with game.lock:
                if game.running:
                    game.finish()
        elif line == 'reset':
            with game.lock:
                game.reset_map()
        elif len(line) > 2 and line[0] in links and line[1] == ' ':
            send(line[0], line[2:].strip())
        else:
            print('알 수 없는 명령')
    log('서버 종료')

# ===================== 웹 화면 HTML =====================
WEB_PAGE = r'''<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>아레나 서버</title>
<style>
  :root {
    --bg: #0f1218; --panel: #171b23; --line: #262c38; --text: #e8ebf1; --muted: #8b93a5;
    --A: #3b82f6; --B: #ef4444; --ok: #22c55e; --bad: #ef4444; --warn: #f59e0b;
    --tB: #2563eb; --tG: #16a34a; --tY: #d4a000; --tR: #dc2626; --tP: #9333ea; --tW: #e5e7eb; --tX: #1c212b;
  }
  * { box-sizing: border-box; }
  body { margin: 0; background: var(--bg); color: var(--text);
         font-family: -apple-system, "Segoe UI", "Malgun Gothic", "Apple SD Gothic Neo", sans-serif; }
  header { display: flex; align-items: center; gap: 16px; padding: 14px 24px; border-bottom: 1px solid var(--line); }
  header h1 { font-size: 18px; margin: 0; font-weight: 700; letter-spacing: .02em; }
  .chips { display: flex; gap: 8px; margin-left: auto; flex-wrap: wrap; }
  .chip { display: flex; align-items: center; gap: 6px; font-size: 13px; padding: 5px 10px;
          border: 1px solid var(--line); border-radius: 999px; background: var(--panel); }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--muted); }
  .dot.on { background: var(--ok); box-shadow: 0 0 6px var(--ok); }
  .dot.off { background: var(--bad); }
  main { display: grid; grid-template-columns: minmax(360px, 1fr) 400px; gap: 24px; padding: 24px;
         max-width: 1400px; margin: 0 auto; }
  @media (max-width: 900px) { main { grid-template-columns: 1fr; } }

  /* 바닥 */
  .floor-wrap { background: var(--panel); border: 1px solid var(--line); border-radius: 14px; padding: 20px; }
  .axis { display: grid; grid-template-columns: 24px 1fr; grid-template-rows: 20px 1fr; gap: 4px;
          max-width: max(360px, calc(100vh - 170px)); margin: 0 auto; }
  .xlab, .ylab { display: grid; color: var(--muted); font-size: 12px; text-align: center; }
  .xlab { grid-template-columns: repeat(6, 1fr); grid-column: 2; }
  .ylab { grid-template-rows: repeat(6, 1fr); align-items: center; }
  .floor { display: grid; grid-template-columns: repeat(6, 1fr); gap: 6px; aspect-ratio: 1; width: 100%; }
  .tile { position: relative; border-radius: 8px; background: var(--tX); display: flex; align-items: center;
          justify-content: center; font-weight: 800; font-size: clamp(14px, 2.2vw, 26px); color: rgba(255,255,255,.92);
          transition: background .25s; border: 2px solid transparent; }
  .tile.cB { background: var(--tB); } .tile.cG { background: var(--tG); } .tile.cY { background: var(--tY); color: #1a1a1a; }
  .tile.cR { background: var(--tR); } .tile.cP { background: var(--tP); } .tile.cW { background: var(--tW); color: #555; }
  .tile .coord { position: absolute; left: 6px; top: 4px; font-size: 10px; font-weight: 500; opacity: .55; }
  .tile.tunnel { overflow: visible; }
  .tile.tunnel::before, .tile.tunnel::after {          /* 좌·우 벽 */
    content: ""; position: absolute; top: -4px; bottom: -4px; width: 9px; border-radius: 3px; z-index: 3;
    background: repeating-linear-gradient(45deg, #e5e7eb 0 6px, #6b7280 6px 12px); box-shadow: 0 0 6px rgba(0,0,0,.6); }
  .tile.tunnel::before { left: -7px; }
  .tile.tunnel::after { right: -7px; }
  .tile .gate { position: absolute; left: 50%; transform: translateX(-50%); font-size: 13px; font-weight: 800;
                color: #fff; text-shadow: 0 0 3px #000; }
  .tile .gate.top { top: 1px; } .tile .gate.bot { bottom: 1px; }
  .tile .tag { position: absolute; right: 5px; bottom: 3px; font-size: 10px; font-weight: 700;
               background: rgba(0,0,0,.45); color: #fff; padding: 1px 5px; border-radius: 4px; }
  .cart { position: absolute; inset: 14%; border-radius: 50%; display: flex; align-items: center; justify-content: center;
          border: 3px solid #fff; color: #fff; font-size: clamp(16px, 2.4vw, 28px); font-weight: 900;
          box-shadow: 0 2px 10px rgba(0,0,0,.6); z-index: 2; }
  .cart.A { background: var(--A); } .cart.B { background: var(--B); }
  .cart .arrow { position: absolute; inset: -16%; pointer-events: none; }
  .cart .arrow::before { content: ""; position: absolute; left: 50%; top: -2px; transform: translateX(-50%);
          border-left: 9px solid transparent; border-right: 9px solid transparent; border-bottom: 13px solid #fff; }
  .tile.resvA { outline: 3px dashed var(--A); outline-offset: -6px; }
  .tile.resvB { outline: 3px dashed var(--B); outline-offset: -6px; }
  .cart.stun { animation: stun .35s linear infinite; }
  @keyframes stun { 0% { filter: brightness(1); } 50% { filter: brightness(1.8); } 100% { filter: brightness(1); } }
  .legend { display: flex; gap: 14px; flex-wrap: wrap; margin-top: 14px; font-size: 12px; color: var(--muted); }
  .legend span { display: inline-flex; align-items: center; gap: 6px; }
  .legend i { width: 14px; height: 14px; border-radius: 3px; display: inline-block; }

  /* 오른쪽 */
  .side { display: flex; flex-direction: column; gap: 16px; min-width: 0; }
  .card { background: var(--panel); border: 1px solid var(--line); border-radius: 14px; padding: 18px; }
  .timer { text-align: center; }
  .timer .state { font-size: 15px; color: var(--muted); font-weight: 600; }
  .timer .clock { font-size: 56px; font-weight: 800; font-variant-numeric: tabular-nums; line-height: 1.1; margin: 4px 0 10px; }
  .bar { height: 6px; background: var(--line); border-radius: 3px; overflow: hidden; }
  .bar > div { height: 100%; background: var(--ok); transition: width .5s linear; }
  .scores { display: grid; grid-template-columns: 1fr auto 1fr; align-items: center; text-align: center; }
  .scores .name { font-size: 13px; color: var(--muted); }
  .scores .val { font-size: 52px; font-weight: 800; font-variant-numeric: tabular-nums; }
  .scores .A .val { color: var(--A); } .scores .B .val { color: var(--B); }
  .scores .vs { color: var(--muted); font-weight: 700; }
  .sub { font-size: 12px; color: var(--muted); min-height: 16px; }
  .meta { display: flex; justify-content: space-between; font-size: 13px; color: var(--muted); margin-top: 12px; }
  .btns { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 10px; }
  button { font: inherit; font-weight: 700; font-size: 15px; padding: 12px 0; border-radius: 10px; border: 1px solid var(--line);
           background: #222836; color: var(--text); cursor: pointer; }
  button:hover { filter: brightness(1.15); }
  button:disabled { opacity: .4; cursor: default; filter: none; }
  button.start { background: #15803d; border-color: #15803d; }
  button.stop { background: #b91c1c; border-color: #b91c1c; }
  .log { height: 300px; overflow-y: auto; font-family: ui-monospace, Consolas, monospace; font-size: 12px;
         line-height: 1.55; background: #0c0f14; border-radius: 8px; padding: 10px; white-space: pre-wrap; word-break: break-all; }
  .log .t { color: var(--muted); }
  .log .lA { color: #93c5fd; } .log .lB { color: #fca5a5; } .log .lG { color: #fde68a; } .log .lW { color: #86efac; }
  .card h2 { font-size: 13px; color: var(--muted); font-weight: 600; margin: 0 0 10px; }
  .offline { display: none; background: #7f1d1d; color: #fff; text-align: center; padding: 8px; font-size: 14px; }
  .offline.show { display: block; }
</style>
</head>
<body>
<div class="offline" id="offline">서버와 연결이 끊겼어요. 서버가 켜져 있는지 확인하세요 (자동으로 다시 연결)</div>
<header>
  <h1>아레나 서버</h1>
  <div class="chips">
    <div class="chip"><span class="dot" id="dA"></span>카트 A</div>
    <div class="chip"><span class="dot" id="dB"></span>카트 B</div>
    <div class="chip"><span class="dot" id="dL"></span>바닥 LED</div>
  </div>
</header>

<main>
  <section class="floor-wrap">
    <div class="axis">
      <div></div>
      <div class="xlab" id="xlab"></div>
      <div class="ylab" id="ylab"></div>
      <div class="floor" id="floor"></div>
    </div>
    <div class="legend">
      <span><i style="background:var(--tB)"></i>1점</span>
      <span><i style="background:var(--tG)"></i>2점</span>
      <span><i style="background:var(--tY)"></i>3점</span>
      <span><i style="background:var(--tR)"></i>5점</span>
      <span><i style="background:var(--tP)"></i>함정 -2</span>
      <span><i style="background:var(--tW)"></i>시작 칸</span>
      <span><i style="background:var(--tX);border:1px solid var(--line)"></i>꺼짐</span>
      <span><i style="background:repeating-linear-gradient(45deg,#e5e7eb 0 3px,#6b7280 3px 6px);width:6px"></i>터널 벽 (좌·우 막힘, 위·아래로 출입, 점수 ×2)</span>
      <span><i style="background:transparent;outline:2px dashed var(--muted);outline-offset:-2px"></i>이동 중 (예약 칸)</span>
    </div>
  </section>

  <aside class="side">
    <div class="card timer">
      <div class="state" id="state">대기 중</div>
      <div class="clock" id="clock">0:40</div>
      <div class="bar"><div id="bar" style="width:100%"></div></div>
    </div>

    <div class="card">
      <div class="scores">
        <div class="A"><div class="name">카트 A</div><div class="val" id="sA">0</div><div class="sub" id="xA"></div></div>
        <div class="vs">VS</div>
        <div class="B"><div class="name">카트 B</div><div class="val" id="sB">0</div><div class="sub" id="xB"></div></div>
      </div>
      <div class="meta"><span id="consumed">소멸 0 / 22</span><span id="posinfo"></span></div>
    </div>

    <div class="card">
      <div class="btns">
        <button class="start" id="bStart">시작</button>
        <button class="stop" id="bStop">정지</button>
        <button id="bReset">맵 리셋</button>
      </div>
    </div>

    <div class="card">
      <h2>로그</h2>
      <div class="log" id="log"></div>
    </div>
  </aside>
</main>

<script>
const $ = id => document.getElementById(id);
const ARROW = { N: 0, E: 90, S: 180, W: 270 };
let tiles = [], logSeq = 0, last = null, ended = false;

function buildFloor(n) {
  const f = $('floor'); f.innerHTML = ''; tiles = [];
  $('xlab').innerHTML = ''; $('ylab').innerHTML = '';
  for (let i = 0; i < n; i++) {
    $('xlab').insertAdjacentHTML('beforeend', `<div>x${i}</div>`);
    $('ylab').insertAdjacentHTML('beforeend', `<div>y${i}</div>`);
  }
  for (let y = 0; y < n; y++) {
    tiles.push([]);
    for (let x = 0; x < n; x++) {
      const d = document.createElement('div');
      d.className = 'tile';
      f.appendChild(d);
      tiles[y].push(d);
    }
  }
}

function fmt(sec) { const m = Math.floor(sec / 60), s = sec % 60; return `${m}:${String(s).padStart(2, '0')}`; }
function setDot(el, v) { el.className = 'dot' + (v === true ? ' on' : v === false ? ' off' : ''); }
function esc(s) { return s.replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c])); }

function render(st) {
  const n = st.grid;
  if (tiles.length !== n) buildFloor(n);
  if (st.running) ended = false;
  else if (last && last.running) ended = true;          // 게임 중 → 멈춤 = 종료
  const tun = new Set(st.tunnels.map(t => t[0] + ',' + t[1]));
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const el = tiles[y][x], v = st.tiles[y][x], c = st.colors[y][x], isT = tun.has(x + ',' + y);
    let resv = '';
    for (const cid of ['A', 'B']) { const t = st.target && st.target[cid]; if (t && t[0] === x && t[1] === y) resv += ' resv' + cid; }
    el.className = 'tile c' + c + (isT ? ' tunnel' : '') + resv;
    let label = '';
    if (ended) label = '';                               // 끝나면 바닥 전체가 승자 색 → 숫자 숨김
    else if (v === -2) label = '-2';
    else if (v > 0) label = String(v);
    let html = `<span class="coord">${x},${y}</span>${label}`;
    if (isT) html += `<span class="gate top">▲</span><span class="gate bot">▼</span><span class="tag">×2</span>`;
    for (const cid of ['A', 'B']) {
      const p = st.pos[cid];
      if (p && p[0] === x && p[1] === y) {
        const stun = st.stun[cid] > 0 ? ' stun' : '';
        html += `<div class="cart ${cid}${stun}">${cid}<div class="arrow" style="transform:rotate(${ARROW[st.head[cid]] || 0}deg)"></div></div>`;
      }
    }
    el.innerHTML = html;
  }

  const win = st.score.A > st.score.B ? '카트 A 승리' : st.score.B > st.score.A ? '카트 B 승리' : '무승부';
  $('state').textContent = st.running ? '게임 중' : ended ? '종료 · ' + win : '대기 중';
  const rem = st.running ? st.remaining : ended ? 0 : st.game_seconds;
  $('clock').textContent = fmt(rem);
  const pct = Math.max(0, Math.min(100, rem / st.game_seconds * 100));
  $('bar').style.width = pct + '%';
  $('bar').style.background = rem <= 10 && st.running ? 'var(--bad)' : rem <= 30 && st.running ? 'var(--warn)' : 'var(--ok)';

  $('sA').textContent = st.score.A; $('sB').textContent = st.score.B;
  for (const cid of ['A', 'B']) {
    const p = st.pos[cid], parts = [];
    if (p) parts.push(`(${p[0]},${p[1]}) ${st.head[cid] || ''}`);
    if (st.stun[cid] > 0) parts.push(`스턴 ${st.stun[cid].toFixed(1)}초`);
    $('x' + cid).textContent = parts.join(' · ');
  }
  $('consumed').textContent = `소멸 ${st.consumed} / ${st.reset_threshold}  (다 차면 맵 리셋)`;

  setDot($('dA'), st.links.A); setDot($('dB'), st.links.B); setDot($('dL'), st.led);
  $('bStart').disabled = st.running;
  $('bStop').disabled = !st.running;

  if (st.log.length) {
    const box = $('log'), atBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
    for (const [seq, ts, line] of st.log) {
      logSeq = Math.max(logSeq, seq);
      const cls = line.startsWith('[A]') ? 'lA' : line.startsWith('[B]') ? 'lB' : line.startsWith('[GAME]') ? 'lG' : line.startsWith('[WEB]') ? 'lW' : '';
      box.insertAdjacentHTML('beforeend', `<div class="${cls}"><span class="t">${ts}</span> ${esc(line)}</div>`);
    }
    while (box.children.length > 400) box.firstChild.remove();
    if (atBottom) box.scrollTop = box.scrollHeight;
  }
  last = st;
}

async function poll() {
  try {
    const r = await fetch('/api/state?since=' + logSeq, { cache: 'no-store' });
    render(await r.json());
    $('offline').classList.remove('show');
  } catch (e) {
    $('offline').classList.add('show');
    setDot($('dA'), null); setDot($('dB'), null); setDot($('dL'), null);
  }
  setTimeout(poll, 500);
}

async function cmd(c) {
  try { await fetch('/api/cmd', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ cmd: c }) }); }
  catch (e) {}
}
$('bStart').onclick = () => cmd('start');
$('bStop').onclick = () => { if (confirm('게임을 지금 끝낼까요? (점수로 승자 결정)')) cmd('stop'); };
$('bReset').onclick = () => { if (confirm('맵을 새로 만들까요?')) cmd('reset'); };

buildFloor(6);
poll();
</script>
</body>
</html>
'''


if __name__ == '__main__':
    main()