# Two-Glove Setup: Mouse Glove + IoT Servo Glove

## Final architecture

The two gloves are distinguished by using different BLE output types.

### Mouse glove

Existing `Test5.ino` behavior stays as-is:

```text
strain sensors + IMU
        ↓
Nano 33 BLE Rev2
        ↓
Test5 sensor / gesture logic
        ↓
BLE HID Mouse
        ↓
Windows
```

The laptop treats this glove as a normal Bluetooth mouse.

### IoT servo glove

The IoT glove does NOT send BLE HID mouse clicks.

```text
A0 / A1 strain sensors
        ↓
Nano 33 BLE Rev2
        ↓
Test5-style baseline / delta / slope detection
        ↓
custom BLE event

A0 -> event 1
A1 -> event 2
        ↓
Laptop Python bridge
        ↓
USB Serial
        ↓
Arduino UNO
        ↓
D9 / D10 servos
```

markdown
# Two-Glove Setup: Mouse Glove + IoT Servo Glove

두 개의 장갑을 서로 다른 BLE 방식으로 구분해서 사용하는 프로젝트입니다.

## 전체 구조

### 마우스 글러브
기존 `Test5.ino` 그대로 동작합니다.

스트레인 센서 + IMU
↓
Nano 33 BLE Rev2
↓
Test5 센서/제스처 로직
↓
BLE HID 마우스
↓
Windows

노트북은 이 장갑을 그냥 평범한 블루투스 마우스로 인식합니다.

### IoT 서보 글러브
이 장갑은 BLE HID 마우스 클릭을 보내지 않습니다. 대신 커스텀 BLE 이벤트를 씁니다.

A0 / A1 스트레인 센서
↓
Nano 33 BLE Rev2
↓
Test5 방식 감지 로직
↓
커스텀 BLE 이벤트 (A0→1, A1→2)
↓
노트북 파이썬 브릿지
↓
USB 시리얼
↓
Arduino UNO
↓
D9 / D10 서보


커스텀 BLE 캐릭터리스틱을 쓰기 때문에, 노트북 입장에서는 이 장갑이 마우스 글러브랑 완전히 다른 장치로 구분됩니다.

---

## 1. 나노 코드 (`IoT_Servo_Glove_Nano33BLE.ino`)

**역할:** A0/A1 스트레인 센서 값을 읽고, 손가락이 굽혀지는 순간을 감지해서 BLE로 이벤트를 쏩니다.

**필요 파일:** 같은 폴더에 `test5_config.h`가 반드시 있어야 컴파일됩니다 (민감도, 임계값 같은 설정값이 여기 정의돼 있음).

**동작 방식:**
- A0가 굽혀지면 → BLE event `1` 전송 → (나중에 UNO에서 D9 선풍기 작동)
- A1이 굽혀지면 → BLE event `2` 전송 → (나중에 UNO에서 D10 무드등 작동)
- 굽힘 하나당 이벤트 딱 한 번만 나가도록 "재무장(rearm)" 로직이 들어있어서, 손가락을 계속 굽히고 있어도 이벤트가 여러 번 안 나갑니다.
- 기준선(baseline)이 틀어지면 자동으로 다시 잡아주는 기능도 있습니다.

**BLE 정보:**
- 장치 이름: `IoT Servo Glove`
- 데이터 형식: 2바이트 `[seq, event]` (seq는 이벤트마다 1씩 증가, event는 1 또는 2)

**시리얼 모니터 명령 (115200 보드레이트):**
| 키 | 기능 |
|---|---|
| `d` | 디버그 출력 켜기/끄기 |
| `b` | 기준선 다시 잡기 |
| `s` | 센서 방향 뒤집기 |
| `-` / `+` | 민감도 조절 |
| `1` / `2` | 이벤트 수동 발생 (테스트용) |

---

## 2. 우노 코드 (`UNO_Servo_Receiver.ino`)

**역할:** 노트북에서 시리얼로 `'1'` 또는 `'2'` 문자가 오면 해당 서보를 움직입니다.

**보드레이트:** 9600

**동작:**

| 입력 | 서보 | 동작 |
|---|---|---|
| `'1'` | D9 (선풍기) | 홈 140° → 60° → 500ms 유지 → 140° 복귀 |
| `'2'` | D10 (무드등) | 홈 140° → 0° → 400ms 유지 → 140° 복귀 |

전원이 켜지면 두 서보 다 140°에서 시작합니다.

---

## 3. 노트북 브릿지 (`iot_glove_ble_to_uno.py`)

**역할:** BLE로 들어오는 나노의 이벤트를 받아서, 그대로 USB 시리얼을 통해 UNO로 전달하는 중계 프로그램입니다.

**동작 순서 (내부적으로):**
1. `IoT Servo Glove`라는 이름의 BLE 장치를 스캔
2. 연결 후 1.5초 안정화 대기 (이 대기가 없으면 Windows에서 "Unreachable" 오류가 남)
3. notify 구독 시도 → 실패하면 자동으로 폴링(0.05초 간격) 모드로 전환
4. 이벤트가 오면 `1` 또는 `2` 문자를 UNO로 전송
5. 연결이 끊기면 2초 후 자동 재연결 시도

**실행 방법:**
```bat
py iot_glove_ble_to_uno.py --port COM9
```
COM 포트 번호는 장치관리자에서 확인한 뒤, 실행할 때마다 `--port`로 지정합니다 (고정 아님).

**기타 옵션:**
- `--poll` : notify 안 쓰고 폴링만 강제 사용
- `--no-serial` : UNO 연결 없이 BLE만 테스트

**종료:** `ESC` 키

**필요 패키지:**
```bat
py -m pip install bleak pyserial pynput
```

---

## 작동 순서 (실제 사용할 때)

1. `IoT_Servo_Glove_Nano33BLE.ino`를 `test5_config.h`와 함께 나노에 업로드
2. `UNO_Servo_Receiver.ino`를 우노에 업로드
3. 우노를 노트북에 USB로 연결
4. 아두이노 시리얼 모니터를 켜놨다면 반드시 닫기 (포트 충돌 방지)
5. 노트북에서 파이썬 브릿지 실행 (`--port`에 실제 COM 번호 입력)
6. 브릿지가 `IoT Servo Glove`를 찾아서 BLE로 자동 연결
7. 손가락을 굽히면 A0/A1 이벤트가 → 브릿지 → 우노 → 서보 순서로 전달됨
8. 끝낼 때는 `ESC`/A1 events are forwarded to the UNO.
