"""
IoT Servo Glove -> BLE -> 노트북 -> USB Serial -> Arduino UNO  브릿지
(동작 복원 버전)

진단으로 밝혀진 내용 반영:
  · 원인은 나노가 아니라 윈도우 WinRT 의 GATT 세션 타이밍이었음
    -> 연결 직후 곧바로 GATT 요청을 보내면 "Unreachable" 이 남
    -> 안정화 대기 + GATT 캐시 무시로 해결 (20/20 성공 확인)
  · UNO 스케치는 Serial.begin(9600) 이므로 브릿지도 9600 사용
    (예전 브릿지가 115200 으로 열던 것이 잘못이었음)
  · notify 를 먼저 시도하고, 실패하면 자동으로 폴링으로 전환

실행:
    py iot_glove_ble_to_uno.py                  (COM9, 9600)
    py iot_glove_ble_to_uno.py --port COM9
    py iot_glove_ble_to_uno.py --poll           (폴링 모드 강제)
    py iot_glove_ble_to_uno.py --no-serial      (UNO 없이 BLE 만 테스트)

종료: ESC
"""

import argparse
import asyncio
import sys
import time

from bleak import BleakClient, BleakScanner

try:
    import serial  # pyserial
except ImportError:
    serial = None

try:
    import msvcrt  # 윈도우 전용 키 입력
except ImportError:
    msvcrt = None


# ===================== 설정 =====================

DEVICE_NAME = "IoT Servo Glove"
EVENT_UUID = "9c1b0002-7b3a-4f31-9c80-7e6b8f991001"

DEFAULT_PORT = "COM9"
DEFAULT_BAUD = 9600          # ★ UNO_Servo_Receiver.ino 의 Serial.begin(9600) 과 일치

STABILIZE_SEC = 1.5          # ★ 연결 후 안정화 대기 (이게 없으면 Unreachable)
POLL_INTERVAL = 0.05         # 폴링 모드 주기 (20Hz)
RECONNECT_SEC = 2.0

EVENT_TO_CHAR = {1: b"1", 2: b"2"}
EVENT_LABEL = {1: "D9 선풍기", 2: "D10 무드등"}

# ================================================

T0 = time.monotonic()
stop_requested = False


def log(msg):
    print(f"[{time.monotonic() - T0:7.1f}s] {msg}", flush=True)


def check_esc():
    """ESC 가 눌렸는지 논블로킹으로 확인"""
    global stop_requested
    if msvcrt is None:
        return False
    while msvcrt.kbhit():
        if msvcrt.getch() == b"\x1b":
            stop_requested = True
    return stop_requested


# ===================== UNO 시리얼 =====================

class UnoLink:
    def __init__(self, port, baud, enabled=True):
        self.port = port
        self.baud = baud
        self.enabled = enabled
        self.ser = None

    def open(self):
        if not self.enabled:
            log("UNO 시리얼 비활성화 모드 (--no-serial)")
            return
        if serial is None:
            log("!!! pyserial 이 없습니다:  py -m pip install pyserial")
            sys.exit(1)

        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        log(f"UNO 시리얼 연결: {self.port} @ {self.baud}")

        # 포트를 열면 UNO 가 자동 리셋됩니다. 부팅을 기다려야 첫 명령이 씹히지 않습니다.
        log("UNO 리셋 대기 중 (2초)...")
        time.sleep(2.0)
        self.drain()

    def send_event(self, event_id):
        ch = EVENT_TO_CHAR.get(event_id)
        if ch is None:
            log(f"    (알 수 없는 event id: {event_id} - 무시)")
            return
        label = EVENT_LABEL.get(event_id, "?")
        if self.ser is None:
            log(f"    -> [시뮬] UNO 로 '{ch.decode()}' ({label})")
            return
        self.ser.write(ch)
        self.ser.flush()
        log(f"    -> UNO 로 '{ch.decode()}' 전송  ({label})")

    def drain(self):
        """UNO 가 보낸 응답을 읽어서 출력"""
        if self.ser is None:
            return
        try:
            while self.ser.in_waiting:
                line = self.ser.readline().decode("utf-8", errors="replace").strip()
                if line:
                    log(f"    <- UNO: {line}")
        except Exception:
            pass

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
                log("UNO 시리얼 포트 닫음")
            except Exception:
                pass


# ===================== BLE =====================

class GloveSession:
    """한 번의 BLE 연결 동안의 상태"""

    def __init__(self, uno):
        self.uno = uno
        self.last_seq = None
        self.disconnected = asyncio.Event()

    def on_disconnect(self, client):
        log("<<< BLE 연결 끊김")
        self.disconnected.set()

    def handle_payload(self, data):
        """[seq, event] 2바이트를 해석. 새 이벤트면 UNO 로 전달."""
        if len(data) < 2:
            return
        seq, event_id = data[0], data[1]

        # 첫 수신은 기준점만 잡고 발동하지 않음 (재연결 시 과거 이벤트 재실행 방지)
        if self.last_seq is None:
            self.last_seq = seq
            log(f"    기준 seq={seq} 설정 (첫 수신, 동작 안 함)")
            return

        if seq == self.last_seq:
            return

        self.last_seq = seq
        if event_id == 0:
            return

        log(f"*** EVENT {event_id} 수신 (seq={seq})")
        self.uno.send_event(event_id)
        self.uno.drain()


async def run_once(uno, force_poll):
    """스캔 -> 연결 -> 이벤트 수신. 끊기면 리턴."""
    log(f"BLE 스캔: '{DEVICE_NAME}'")
    device = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=10)
    if device is None:
        log("장치를 찾지 못했습니다.")
        return

    log(f"발견: {device.address}")
    session = GloveSession(uno)

    kwargs = dict(timeout=30.0, disconnected_callback=session.on_disconnect)
    try:
        # ★ 윈도우 GATT 캐시 무시 - 스케치를 바꿔도 옛 테이블을 쓰지 않게 함
        client = BleakClient(device, winrt={"use_cached_services": False}, **kwargs)
    except TypeError:
        client = BleakClient(device, **kwargs)

    log("연결 시도...")
    await client.connect()
    log(f">>> 연결됨 (is_connected={client.is_connected})")

    # ★ 핵심: 여기서 기다리지 않으면 WinRT 가 아직 준비 안 돼서 Unreachable
    log(f"안정화 대기 {STABILIZE_SEC}초...")
    waited = 0.0
    while waited < STABILIZE_SEC:
        await asyncio.sleep(0.1)
        waited += 0.1
        if not client.is_connected:
            log("!!! 안정화 중 연결이 끊겼습니다.")
            return

    use_notify = not force_poll
    if use_notify:
        try:
            def cb(_char, data):
                session.handle_payload(bytes(data))

            await client.start_notify(EVENT_UUID, cb)
            log("notify 구독 성공. 이벤트 대기 중... (ESC 로 종료)")
        except Exception as e:
            log(f"notify 실패 -> 폴링 모드로 전환 ({type(e).__name__}: {e})")
            use_notify = False

    # 초기 seq 기준점 잡기
    try:
        first = await client.read_gatt_char(EVENT_UUID)
        session.handle_payload(bytes(first))
    except Exception as e:
        log(f"초기 read 실패 (무시하고 진행): {type(e).__name__}: {e}")

    if not use_notify:
        log("폴링 모드로 이벤트 감시 중... (ESC 로 종료)")

    # ---- 메인 루프 ----
    while client.is_connected and not check_esc():
        if use_notify:
            await asyncio.sleep(0.1)
            uno.drain()
        else:
            try:
                data = await client.read_gatt_char(EVENT_UUID)
                session.handle_payload(bytes(data))
            except Exception as e:
                log(f"read 실패: {type(e).__name__}: {e}")
                break
            await asyncio.sleep(POLL_INTERVAL)

        if session.disconnected.is_set():
            break

    try:
        if use_notify and client.is_connected:
            await client.stop_notify(EVENT_UUID)
    except Exception:
        pass
    try:
        await client.disconnect()
    except Exception:
        pass


async def main_async(args):
    uno = UnoLink(args.port, args.baud, enabled=not args.no_serial)
    uno.open()

    print()
    log("=== 브릿지 시작.  ESC 를 누르면 종료합니다. ===")
    print()

    try:
        while not check_esc():
            try:
                await run_once(uno, args.poll)
            except Exception as e:
                log(f"BLE 오류: {type(e).__name__}: {e}")

            if check_esc():
                break
            log(f"{RECONNECT_SEC}초 후 재연결 시도...")

            waited = 0.0
            while waited < RECONNECT_SEC:
                await asyncio.sleep(0.2)
                waited += 0.2
                if check_esc():
                    break
    finally:
        uno.close()
        log("브릿지 종료.")


def main():
    p = argparse.ArgumentParser(description="IoT Servo Glove BLE -> UNO 브릿지")
    p.add_argument("--port", default=DEFAULT_PORT, help=f"UNO COM 포트 (기본 {DEFAULT_PORT})")
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"보드레이트 (기본 {DEFAULT_BAUD})")
    p.add_argument("--poll", action="store_true", help="notify 안 쓰고 폴링만 사용")
    p.add_argument("--no-serial", action="store_true", help="UNO 없이 BLE 만 테스트")
    args = p.parse_args()

    if msvcrt is None:
        print("(윈도우가 아니어서 ESC 종료가 비활성화됩니다. Ctrl+C 로 종료하세요.)")

    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        print("\nCtrl+C 로 종료됨.")


if __name__ == "__main__":
    main()
