/*
 * IoT Servo Glove - Nano 33 BLE
 *
 * A0 / A1 스트레인 센서의 굽힘을 감지해서 BLE 커스텀 이벤트를 보냅니다.
 *
 *   A0 굽힘 -> event 1 -> (노트북 브릿지) -> UNO '1' -> D9  선풍기
 *   A1 굽힘 -> event 2 -> (노트북 브릿지) -> UNO '2' -> D10 무드등
 *
 * ============================================================
 *  센서 감지 로직은 Test5.ino 의 FiberSensor 방식을 사용합니다.
 *
 *  Test5 와 다른 점:
 *   · HID 마우스 / IMU / 드래그 / 더블클릭 없음
 *   · 굽힘이 "시작"되는 순간(pressedEdge)에 이벤트 1회 발송
 *
 *   · A0 / A1 임계값을 통일했습니다.
 *     Test5 는 A1 이 드래그 담당이라 일부러 둔감했지만(slope 130 vs 70),
 *     여기서는 둘 다 그냥 버튼이므로 같은 기준으로 인식해야 자연스럽습니다.
 *     저항 절대값이 달라도 "기준선 대비 변화량"으로 판정하므로
 *     같은 임계값을 써도 문제없습니다.
 *
 *  Test5 대비 개선한 점:
 *   1) 기준선을 A0/A1 동시에 측정
 *      순차 측정이면 그 사이 손이 움직였을 때 한쪽만 틀어집니다.
 *
 *   2) 기준선 자동 복구
 *      신호는 조용한데 델타만 큰 상태가 3초 이상 지속되면
 *      기준선이 잘못 잡힌 것으로 보고 자동 재설정합니다.
 *
 *   3) 센서 방향(activeSign) 런타임 전환 (s 명령)
 *
 *   4) 민감도 런타임 조절 (- / + 명령)
 *
 *   5) ★ 한 번 굽히면 반드시 한 번만 인식 (재무장 방식)
 *      민감도를 높이면 임계값이 노이즈 수준까지 내려가서,
 *      한 번 굽히고 있는 동안 delta 가 press/release 경계를 계속
 *      넘나들며 이벤트가 여러 번 나가는 문제가 있었습니다.
 *      -> 이벤트를 한 번 보내면 그 채널을 "잠금" 상태로 두고,
 *         손가락이 실제로 쉼 위치로 돌아와 REARM_QUIET_MS 동안
 *         머물러야만 다음 이벤트를 허용합니다.
 *         press 플래그가 노이즈로 아무리 떨려도 이벤트는 1회입니다.
 * ============================================================
 *
 *  BLE 캐릭터리스틱은 2바이트 [seq, event] 입니다.
 *    seq   : 이벤트마다 1씩 증가 (0~255 순환)
 *    event : 1 또는 2
 *
 *  시리얼 모니터(115200) 명령:
 *    d  = 디버그 출력 토글
 *    b  = 기준선 다시 잡기 (손을 편 채로)
 *    s  = 센서 방향 뒤집기
 *    -  = 더 민감하게    +  = 덜 민감하게    ?  = 현재값 보기
 *    1  = event 1 강제 발생    2 = event 2 강제 발생
 */

#include <ArduinoBLE.h>
#include "test5_config.h"

#if __has_include("nrf.h")
  #include "nrf.h"
  #define HAVE_NRF_POWER 1
#endif

// ============================================================
//  BLE 설정
// ============================================================

const char* DEVICE_NAME  = "IoT Servo Glove";
const char* SERVICE_UUID = "9c1b0001-7b3a-4f31-9c80-7e6b8f991001";
const char* EVENT_UUID   = "9c1b0002-7b3a-4f31-9c80-7e6b8f991001";

BLEService gloveService(SERVICE_UUID);
BLECharacteristic eventCharacteristic(EVENT_UUID, BLERead | BLENotify, 2);

// ============================================================
//  IoT 글러브 전용 상수
// ============================================================

constexpr uint8_t PIN_STRAIN_LEFT  = A0;   // event 1
constexpr uint8_t PIN_STRAIN_RIGHT = A1;   // event 2

// A0 / A1 공통 기준 임계값 (민감도 배율이 여기에 곱해집니다)
constexpr int   BASE_PRESS_DELTA   = 12;
constexpr int   BASE_RELEASE_DELTA = 6;
constexpr float BASE_PRESS_SLOPE   = 70.0f;

// 임계값이 노이즈 수준까지 내려가지 않도록 하한을 둡니다 (raw 노이즈 약 ±2)
constexpr int MIN_PRESS_DELTA   = 4;
constexpr int MIN_RELEASE_DELTA = 2;
constexpr int MIN_HYSTERESIS    = 2;   // press 와 release 사이 최소 간격

// 이벤트를 보낸 뒤, 손가락이 쉼 위치로 돌아와 이만큼 머물러야
// 다음 이벤트를 허용합니다. "한 번 굽힘 = 한 번 인식" 의 핵심.
constexpr uint32_t REARM_QUIET_MS = 400;

// UNO 서보 동작(유지 500 + 복귀 300 + 정착 60 = 약 860ms)보다 길게
constexpr uint32_t EVENT_REFRACTORY_MS = 900;

// 신호는 조용한데 델타만 큰 상태가 이만큼 지속되면 기준선 자동 재설정
constexpr uint32_t BASELINE_STUCK_MS = 3000;

// 이 시간 이상 계속 pressed 상태면 실제 제스처가 아니라 드리프트/오탐으로
// 보고 강제로 풀어줍니다. 실제 굽힘 동작보다 훨씬 길게 잡아야 합니다.
constexpr uint32_t MAX_PRESS_HOLD_MS = 2500;

constexpr uint32_t DEBUG_INTERVAL_MS = 100;

bool debugOutputEnabled = false;

// 임계값 배율. 작을수록 민감 (살짝만 굽혀도 반응).
float sensitivityScale = 0.30f;

// ============================================================
//  FiberSensor
// ============================================================

struct FiberSensor
{
    const char *name;
    uint8_t pin;
    uint8_t eventId;
    int activeSign;
    int pressDelta;
    int releaseDelta;
    float pressSlope;
    int raw;
    int signedDelta;
    float baseline;
    float slope;
    bool pressed;
    bool pressedEdge;
    bool releasedEdge;
    bool releaseCandidate;
    bool eventArmed;
    uint32_t pressedAtMs;
    uint32_t releaseCandidateSinceMs;
    uint32_t lastSampleMs;
    uint32_t stuckSinceMs;
    uint32_t quietSinceMs;
    int noiseP2P;          // 부팅 시 실측한 raw 노이즈 폭 (peak-to-peak)
    int valueWindow[STRAIN_SLOPE_BUFFER_SIZE];
    uint32_t timeWindow[STRAIN_SLOPE_BUFFER_SIZE];
    uint8_t windowIndex;
    uint8_t windowCount;
};

FiberSensor leftSensor =
{
    "A0", PIN_STRAIN_LEFT, 1,
    STRAIN_ACTIVE_SIGN_LEFT,
    BASE_PRESS_DELTA, BASE_RELEASE_DELTA, BASE_PRESS_SLOPE,
    0, 0, 0.0f, 0.0f,
    false, false, false, false, true,
    0, 0, 0, 0, 0, 0,
    {0}, {0}, 0, 0
};

FiberSensor rightSensor =
{
    "A1", PIN_STRAIN_RIGHT, 2,
    STRAIN_ACTIVE_SIGN_RIGHT,
    BASE_PRESS_DELTA, BASE_RELEASE_DELTA, BASE_PRESS_SLOPE,
    0, 0, 0.0f, 0.0f,
    false, false, false, false, true,
    0, 0, 0, 0, 0, 0,
    {0}, {0}, 0, 0
};

// ============================================================
//  상태
// ============================================================

uint8_t  eventSeq      = 0;
uint8_t  payload[2]    = {0, 0};
uint32_t lastEventMs   = 0;
bool     bleConnected  = false;
uint32_t connectedAtMs = 0;

// ------------------------------------------------------------

void stamp()
{
    Serial.print("[");
    Serial.print(millis());
    Serial.print(" ms] ");
}

void printResetReason()
{
#ifdef HAVE_NRF_POWER
    uint32_t r = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = 0xFFFFFFFF;
    stamp();
    Serial.print("RESETREAS = 0x");
    Serial.print(r, HEX);
    if (r == 0)            Serial.println("  (전원인가/브라운아웃)");
    else if (r & 0x1)      Serial.println("  (리셋핀/업로드)");
    else if (r & 0x8)      Serial.println("  (*** CPU LOCKUP ***)");
    else                   Serial.println();
#endif
}

// ------------------------------------------------------------
//  민감도 적용 (A0 / A1 동일)
// ------------------------------------------------------------

void applyToSensor(FiberSensor &sensor)
{
    int pd = (int)roundf(BASE_PRESS_DELTA * sensitivityScale);
    int rd = (int)roundf(BASE_RELEASE_DELTA * sensitivityScale);

    if (pd < MIN_PRESS_DELTA)   pd = MIN_PRESS_DELTA;
    if (rd < MIN_RELEASE_DELTA) rd = MIN_RELEASE_DELTA;

    // ★ 실측 노이즈 기반 하한
    // 이 센서가 가만히 있을 때 raw 가 noiseP2P 만큼 저절로 흔들리므로,
    // releaseDelta 가 그보다 작으면 노이즈만으로 "안 눌린 상태"를
    // 확정 못 하고 pressed 에 갇히는 오발동이 생깁니다.
    // (실제로 A0 가 손을 편 상태에서도 delta 3~6 사이를 맴돌며
    //  release 확정을 못 해 계속 눌린 것으로 남았던 문제)
    int noiseMinRelease = sensor.noiseP2P + 1;
    int noiseMinPress   = noiseMinRelease + MIN_HYSTERESIS;

    if (rd < noiseMinRelease) rd = noiseMinRelease;
    if (pd < noiseMinPress)   pd = noiseMinPress;

    // press 와 release 사이에 최소 간격을 반드시 확보
    if (pd - rd < MIN_HYSTERESIS)
    {
        pd = rd + MIN_HYSTERESIS;
    }

    sensor.pressDelta   = pd;
    sensor.releaseDelta = rd;
    sensor.pressSlope   = BASE_PRESS_SLOPE * sensitivityScale;
}

void applySensitivity()
{
    applyToSensor(leftSensor);
    applyToSensor(rightSensor);
}

void printSensitivity()
{
    stamp();
    Serial.print("민감도 배율 = ");
    Serial.print(sensitivityScale, 2);
    Serial.println();

    stamp();
    Serial.print("  A0  노이즈=");
    Serial.print(leftSensor.noiseP2P);
    Serial.print("  pressDelta=");
    Serial.print(leftSensor.pressDelta);
    Serial.print("  releaseDelta=");
    Serial.print(leftSensor.releaseDelta);
    Serial.print("  pressSlope=");
    Serial.println(leftSensor.pressSlope, 1);

    stamp();
    Serial.print("  A1  노이즈=");
    Serial.print(rightSensor.noiseP2P);
    Serial.print("  pressDelta=");
    Serial.print(rightSensor.pressDelta);
    Serial.print("  releaseDelta=");
    Serial.print(rightSensor.releaseDelta);
    Serial.print("  pressSlope=");
    Serial.println(rightSensor.pressSlope, 1);
}

void changeSensitivity(float factor)
{
    sensitivityScale *= factor;

    if (sensitivityScale < 0.10f) sensitivityScale = 0.10f;
    if (sensitivityScale > 3.00f) sensitivityScale = 3.00f;

    applySensitivity();
    printSensitivity();
}

// ------------------------------------------------------------
//  센서 상태 초기화
// ------------------------------------------------------------

void resetSensorState(FiberSensor &sensor, float baseline, int noiseP2P)
{
    sensor.baseline = baseline;
    sensor.raw = analogRead(sensor.pin);
    sensor.signedDelta = 0;
    sensor.slope = 0.0f;
    sensor.pressed = false;
    sensor.pressedEdge = false;
    sensor.releasedEdge = false;
    sensor.releaseCandidate = false;
    sensor.eventArmed = true;
    sensor.pressedAtMs = 0;
    sensor.releaseCandidateSinceMs = 0;
    sensor.lastSampleMs = millis();
    sensor.stuckSinceMs = 0;
    sensor.quietSinceMs = 0;
    sensor.noiseP2P = noiseP2P;
    sensor.windowIndex = 0;
    sensor.windowCount = 0;

    for (uint8_t i = 0; i < STRAIN_SLOPE_BUFFER_SIZE; i++)
    {
        sensor.valueWindow[i] = sensor.raw;
        sensor.timeWindow[i] = sensor.lastSampleMs;
    }
}

// ------------------------------------------------------------
//  A0 / A1 기준선을 같은 시간창에서 동시에 측정
// ------------------------------------------------------------

void captureBaselines()
{
    pinMode(leftSensor.pin, INPUT);
    pinMode(rightSensor.pin, INPUT);

    uint32_t startMs = millis();
    long sumLeft = 0;
    long sumRight = 0;
    int count = 0;

    // 측정 구간 동안의 raw 최소/최대값 -> 실제 노이즈 폭(peak-to-peak) 계산용
    int minLeft = 4095,  maxLeft = 0;
    int minRight = 4095, maxRight = 0;

    while (millis() - startMs < STRAIN_BASELINE_CAPTURE_MS)
    {
        int vl = analogRead(leftSensor.pin);
        int vr = analogRead(rightSensor.pin);

        sumLeft  += vl;
        sumRight += vr;
        count++;

        if (vl < minLeft)  minLeft = vl;
        if (vl > maxLeft)  maxLeft = vl;
        if (vr < minRight) minRight = vr;
        if (vr > maxRight) maxRight = vr;

        delay(STRAIN_SAMPLE_INTERVAL_MS);
    }

    float baseLeft  = (count > 0) ? ((float)sumLeft  / (float)count)
                                  : (float)analogRead(leftSensor.pin);
    float baseRight = (count > 0) ? ((float)sumRight / (float)count)
                                  : (float)analogRead(rightSensor.pin);

    int noiseLeft  = (count > 0) ? (maxLeft  - minLeft)  : 0;
    int noiseRight = (count > 0) ? (maxRight - minRight) : 0;

    resetSensorState(leftSensor, baseLeft, noiseLeft);
    resetSensorState(rightSensor, baseRight, noiseRight);

    stamp();
    Serial.print("기준선  A0 = ");
    Serial.print(baseLeft, 1);
    Serial.print(" (노이즈 ");
    Serial.print(noiseLeft);
    Serial.print(")   A1 = ");
    Serial.print(baseRight, 1);
    Serial.print(" (노이즈 ");
    Serial.print(noiseRight);
    Serial.println(")");
}

void resetReleaseCandidate(FiberSensor &sensor)
{
    sensor.releaseCandidate = false;
    sensor.releaseCandidateSinceMs = 0;
}

// ------------------------------------------------------------
//  센서 갱신
// ------------------------------------------------------------

void updateFiberSensor(FiberSensor &sensor)
{
    sensor.pressedEdge = false;
    sensor.releasedEdge = false;

    uint32_t nowMs = millis();
    uint32_t elapsedMs = nowMs - sensor.lastSampleMs;

    if (elapsedMs < STRAIN_SAMPLE_INTERVAL_MS)
    {
        return;
    }

    int newRaw = analogRead(sensor.pin);
    sensor.raw = newRaw;
    sensor.signedDelta = sensor.activeSign * (sensor.raw - (int)sensor.baseline);

    sensor.valueWindow[sensor.windowIndex] = newRaw;
    sensor.timeWindow[sensor.windowIndex] = nowMs;
    sensor.windowIndex = (sensor.windowIndex + 1) % STRAIN_SLOPE_BUFFER_SIZE;

    if (sensor.windowCount < STRAIN_SLOPE_BUFFER_SIZE)
    {
        sensor.windowCount++;
    }

    uint8_t oldestIndex =
        (sensor.windowIndex + STRAIN_SLOPE_BUFFER_SIZE - sensor.windowCount)
        % STRAIN_SLOPE_BUFFER_SIZE;

    for (uint8_t i = 0; i < sensor.windowCount; i++)
    {
        uint8_t index =
            (sensor.windowIndex + STRAIN_SLOPE_BUFFER_SIZE - 1 - i)
            % STRAIN_SLOPE_BUFFER_SIZE;

        if (nowMs - sensor.timeWindow[index] >= STRAIN_SLOPE_WINDOW_MS)
        {
            oldestIndex = index;
            break;
        }
    }

    int windowDelta =
        sensor.activeSign * (newRaw - sensor.valueWindow[oldestIndex]);
    uint32_t windowElapsedMs = nowMs - sensor.timeWindow[oldestIndex];

    if (windowElapsedMs == 0)
    {
        windowElapsedMs = elapsedMs;
    }

    float windowSlope =
        ((float)windowDelta * 1000.0f) / (float)windowElapsedMs;
    sensor.slope += (windowSlope - sensor.slope) * STRAIN_SLOPE_ALPHA;
    sensor.lastSampleMs = nowMs;

    bool atRest = (abs(sensor.signedDelta) <= sensor.releaseDelta);

    // ---- 재무장 판정 ----
    // 이벤트를 한 번 보낸 채널은, 손가락이 실제로 쉼 위치로 돌아와
    // REARM_QUIET_MS 동안 머물러야만 다시 이벤트를 낼 수 있습니다.
    if (!sensor.eventArmed)
    {
        if (!sensor.pressed && atRest)
        {
            if (sensor.quietSinceMs == 0)
            {
                sensor.quietSinceMs = nowMs;
            }
            else if (nowMs - sensor.quietSinceMs >= REARM_QUIET_MS)
            {
                sensor.eventArmed = true;
                sensor.quietSinceMs = 0;
            }
        }
        else
        {
            sensor.quietSinceMs = 0;
        }
    }

    if (!sensor.pressed)
    {
        bool slopeQuiet = fabs(sensor.slope) < (sensor.pressSlope * 0.35f);

        if (atRest && slopeQuiet)
        {
            // 정상 상태: 기준선을 아주 천천히 따라감
            sensor.baseline +=
                ((float)sensor.raw - sensor.baseline) *
                STRAIN_BASELINE_ALPHA;
            sensor.stuckSinceMs = 0;
        }
        else if (!atRest && slopeQuiet)
        {
            // 신호는 조용한데 델타만 크다 = 기준선이 잘못 잡힌 상태
            if (sensor.stuckSinceMs == 0)
            {
                sensor.stuckSinceMs = nowMs;
            }
            else if (nowMs - sensor.stuckSinceMs >= BASELINE_STUCK_MS)
            {
                sensor.baseline = (float)sensor.raw;
                sensor.signedDelta = 0;
                sensor.stuckSinceMs = 0;

                stamp();
                Serial.print(sensor.name);
                Serial.print(" 기준선 자동 재설정 -> ");
                Serial.println(sensor.baseline, 1);
            }
        }
        else
        {
            sensor.stuckSinceMs = 0;
        }

        bool slopePress = sensor.slope >= sensor.pressSlope;
        bool deltaPress = sensor.signedDelta >= sensor.pressDelta;

        if (slopePress || deltaPress)
        {
            sensor.pressed = true;
            sensor.pressedEdge = true;
            sensor.pressedAtMs = nowMs;
            sensor.stuckSinceMs = 0;
            resetReleaseCandidate(sensor);
        }

        return;
    }

    // ★ 장시간 눌림 워치독
    // 실제 굽힘 제스처가 이렇게 오래 유지될 리 없습니다. 이 이상 계속
    // pressed 상태면 기준선이 드리프트해서 노이즈만으로 눌림에 갇힌
    // 것으로 보고, 현재 raw 를 새 기준선으로 삼아 강제로 풀어줍니다.
    // (이 블록은 !pressed 가 아니라 pressed 상태에서만 도니, 위쪽의
    //  "조용한데 델타만 큰" 자동복구와 달리 눌린 채로 갇힌 경우도 잡습니다.)
    if (nowMs - sensor.pressedAtMs >= MAX_PRESS_HOLD_MS)
    {
        sensor.baseline = (float)sensor.raw;
        sensor.pressed = false;
        resetReleaseCandidate(sensor);

        stamp();
        Serial.print(sensor.name);
        Serial.print(" 장시간 눌림 감지 -> 오탐으로 보고 강제 해제, 기준선 = ");
        Serial.println(sensor.baseline, 1);
        return;
    }

    if (atRest)
    {
        if (!sensor.releaseCandidate)
        {
            sensor.releaseCandidate = true;
            sensor.releaseCandidateSinceMs = nowMs;
        }

        if (nowMs - sensor.releaseCandidateSinceMs >= STRAIN_RELEASE_CONFIRM_MS)
        {
            sensor.pressed = false;
            sensor.releasedEdge = true;
            resetReleaseCandidate(sensor);
        }
    }
    else
    {
        resetReleaseCandidate(sensor);
    }
}

// ------------------------------------------------------------
//  BLE 이벤트 전송
// ------------------------------------------------------------

void sendEvent(uint8_t id, const char *label)
{
    eventSeq++;
    payload[0] = eventSeq;
    payload[1] = id;

    eventCharacteristic.writeValue(payload, 2);

    lastEventMs = millis();

    stamp();
    Serial.print("*** EVENT ");
    Serial.print(id);
    Serial.print("  (");
    Serial.print(label);
    Serial.print(")  seq=");
    Serial.print(eventSeq);
    Serial.println(bleConnected ? "  [notify]" : "  [미연결: 값만 갱신]");
}

// ------------------------------------------------------------
//  제스처 -> 이벤트
// ------------------------------------------------------------

void handleGestures()
{
    uint32_t nowMs = millis();

    if (nowMs - lastEventMs < EVENT_REFRACTORY_MS)
    {
        return;
    }

    // A0: 반대쪽(A1) 델타가 크로스토크 한도 이내일 때만 인정
    // (예전에는 "!rightSensor.pressed" 도 같이 봤는데, 반대쪽이
    //  release 가 늦어져 pressed 상태에 오래 머물면 델타는 작아도
    //  이 채널이 영영 막히는 문제가 있었습니다. 델타 크기 하나로 충분합니다.)
    if (leftSensor.pressedEdge &&
        leftSensor.eventArmed &&
        abs(rightSensor.signedDelta) <= STRAIN_OPPOSITE_DELTA_MAX)
    {
        leftSensor.eventArmed = false;
        leftSensor.quietSinceMs = 0;
        sendEvent(leftSensor.eventId, "A0 -> D9 선풍기");
        return;
    }

    if (rightSensor.pressedEdge &&
        rightSensor.eventArmed &&
        abs(leftSensor.signedDelta) <= STRAIN_OPPOSITE_DELTA_MAX)
    {
        rightSensor.eventArmed = false;
        rightSensor.quietSinceMs = 0;
        sendEvent(rightSensor.eventId, "A1 -> D10 무드등");
        return;
    }
}

// ------------------------------------------------------------
//  BLE 콜백
// ------------------------------------------------------------

void onBLEConnected(BLEDevice central)
{
    bleConnected = true;
    connectedAtMs = millis();
    stamp();
    Serial.print(">>> CONNECTED  ");
    Serial.println(central.address());
}

void onBLEDisconnected(BLEDevice central)
{
    bleConnected = false;
    stamp();
    Serial.print("<<< DISCONNECTED  (유지 ");
    Serial.print(millis() - connectedAtMs);
    Serial.println(" ms)  다시 advertising");
}

// ------------------------------------------------------------
//  디버그 / 시리얼 명령
// ------------------------------------------------------------

void printSensorDebug(FiberSensor &sensor)
{
    Serial.print(sensor.name);
    Serial.print(" raw:");   Serial.print(sensor.raw);
    Serial.print(" base:");  Serial.print(sensor.baseline, 0);
    Serial.print(" d:");     Serial.print(sensor.signedDelta);
    Serial.print("/");       Serial.print(sensor.pressDelta);
    Serial.print(" s:");     Serial.print(sensor.slope, 0);
    Serial.print("/");       Serial.print(sensor.pressSlope, 0);
    Serial.print(" p:");     Serial.print(sensor.pressed ? 1 : 0);
    Serial.print(" arm:");   Serial.print(sensor.eventArmed ? 1 : 0);
}

void printDebug()
{
    if (!debugOutputEnabled)
    {
        return;
    }

    static uint32_t lastPrintMs = 0;
    uint32_t nowMs = millis();

    if (nowMs - lastPrintMs < DEBUG_INTERVAL_MS)
    {
        return;
    }

    lastPrintMs = nowMs;

    printSensorDebug(leftSensor);
    Serial.print("   |   ");
    printSensorDebug(rightSensor);
    Serial.print("   ble:");
    Serial.println(bleConnected ? 1 : 0);
}

void flipActiveSign()
{
    leftSensor.activeSign  = -leftSensor.activeSign;
    rightSensor.activeSign = -rightSensor.activeSign;

    stamp();
    Serial.print("센서 방향 전환 -> sign = ");
    Serial.println(leftSensor.activeSign);
    stamp();
    Serial.println("기준선을 다시 잡습니다. 손을 편 채로 기다리세요.");

    captureBaselines();
    applySensitivity();   // 새로 측정된 노이즈로 임계값 재계산
    printSensitivity();
}

void handleSerialCommands()
{
    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();

        if (c == 'd' || c == 'D')
        {
            debugOutputEnabled = !debugOutputEnabled;
            stamp();
            Serial.println(debugOutputEnabled ? "DEBUG ON" : "DEBUG OFF");
        }
        else if (c == 'b' || c == 'B')
        {
            stamp();
            Serial.println("기준선 재측정... 손을 편 채로 가만히 두세요.");
            captureBaselines();
            applySensitivity();   // 새로 측정된 노이즈로 임계값 재계산
            stamp();
            Serial.println("완료.");
            printSensitivity();
        }
        else if (c == 's' || c == 'S')
        {
            flipActiveSign();
        }
        else if (c == '-' || c == '_')
        {
            changeSensitivity(0.8f);      // 임계값 낮춤 = 더 민감
        }
        else if (c == '+' || c == '=')
        {
            changeSensitivity(1.25f);     // 임계값 높임 = 덜 민감
        }
        else if (c == '?')
        {
            printSensitivity();
        }
        else if (c == '1')
        {
            lastEventMs = 0;
            sendEvent(1, "수동 테스트");
        }
        else if (c == '2')
        {
            lastEventMs = 0;
            sendEvent(2, "수동 테스트");
        }
    }
}

// ============================================================

void setup()
{
    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0) < 3000) { }

    Serial.println();
    Serial.println("========== IoT Servo Glove : BOOT ==========");
    printResetReason();

    stamp();
    Serial.print("기준선 측정 중... ");
    Serial.print(STRAIN_BASELINE_CAPTURE_MS);
    Serial.println("ms 동안 손을 편 채로 가만히 두세요.");

    captureBaselines();
    applySensitivity();
    printSensitivity();

    if (!BLE.begin())
    {
        stamp();
        Serial.println("!!! BLE.begin() FAILED !!!");
        while (1);
    }

    BLE.setLocalName(DEVICE_NAME);
    BLE.setDeviceName(DEVICE_NAME);
    BLE.setAdvertisedService(gloveService);

    gloveService.addCharacteristic(eventCharacteristic);
    BLE.addService(gloveService);

    payload[0] = 0;
    payload[1] = 0;
    eventCharacteristic.writeValue(payload, 2);

    BLE.setConnectionInterval(0x000C, 0x0018);

    BLE.setEventHandler(BLEConnected,    onBLEConnected);
    BLE.setEventHandler(BLEDisconnected, onBLEDisconnected);

    BLE.advertise();

    stamp();
    Serial.print("BLE READY   address = ");
    Serial.println(BLE.address());
    stamp();
    Serial.println("A0 굽힘 -> event 1 (D9 선풍기)");
    stamp();
    Serial.println("A1 굽힘 -> event 2 (D10 무드등)");
    stamp();
    Serial.println("명령: d=디버그  b=기준선재측정  s=방향전환");
    stamp();
    Serial.println("      -=더민감  +=덜민감  ?=현재값  1/2=수동이벤트");
    Serial.println("-------------------------------------------");
}

void loop()
{
    BLE.poll();

    handleSerialCommands();

    updateFiberSensor(leftSensor);
    updateFiberSensor(rightSensor);

    handleGestures();
    printDebug();
}
