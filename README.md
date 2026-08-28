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

Because the IoT glove uses a custom BLE characteristic instead of HID mouse
clicks, the laptop can distinguish the IoT glove from the mouse glove.

## IoT glove event mapping

```text
A0 -> BLE event 1 -> UNO '1' -> D9
A1 -> BLE event 2 -> UNO '2' -> D10
```

## Servo actions

### D9 - fan

```text
home 140°
-> 60°
hold 500 ms
-> 140°
```

### D10 - mood light

```text
home 0°
-> 60°
hold 300 ms
-> 0°
```

## Files

### 1. IoT glove Nano

Upload:

```text
IoT_Servo_Glove_Nano33BLE.ino
```

This sketch reads A0/A1, interprets them using the Test5-style method,
and sends BLE event `1` or `2`.

### 2. Arduino UNO

Upload:

```text
UNO_Servo_Receiver.ino
```

Servo signal pins:

```text
D9  -> fan servo
D10 -> mood-light servo
```

### 3. Laptop bridge

Run:

```text
iot_glove_ble_to_uno.py
```

The bridge connects specifically to the BLE device named:

```text
IoT Servo Glove
```

It does not monitor or suppress Windows mouse clicks.

## Python packages

Open CMD and install once:

```bat
py -m pip install bleak pyserial pynput
```

## Run on this laptop

Python file folder:

```text
C:\Users\방하은\Desktop\IoT 최종 코드
```

UNO port:

```text
COM6
```

Commands:

```bat
cd /d "C:\Users\방하은\Desktop\IoT 최종 코드"
py iot_glove_ble_to_uno.py --port COM6
```

## Exit

Press:

```text
ESC
```

The Python bridge exits and closes the UNO serial port.

## Startup order

1. Upload `IoT_Servo_Glove_Nano33BLE.ino` to the IoT glove Nano.
2. Upload `UNO_Servo_Receiver.ino` to the UNO.
3. Connect the UNO to the laptop by USB.
4. Close Arduino Serial Monitor if it is open.
5. Run the Python bridge.
6. The Python program finds `IoT Servo Glove` over BLE and subscribes to its event characteristic.
7. A0/A1 events are forwarded to the UNO.
