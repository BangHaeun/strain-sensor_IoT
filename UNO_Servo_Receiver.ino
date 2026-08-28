#include <Servo.h>

Servo servo9;
Servo servo10;

void setup() {
  Serial.begin(9600);

  // attach 전에 시작 위치를 먼저 지정
  servo9.write(140);   // D9 시작 위치
  servo10.write(140);    // D10 시작 위치

  servo9.attach(9);
  servo10.attach(10);

  delay(300);

  Serial.println("1 = D9 선풍기");
  Serial.println("2 = D10 무드등");
}

void loop() {
  if (Serial.available() > 0) {

    char input = Serial.read();

    // 1 → D9 선풍기
    if (input == '1') {
      servo9.write(60);
      delay(500);
      servo9.write(140);

      Serial.println("D9 동작 완료");
    }

    // 2 → D10 무드등
    else if (input == '2') {
      servo10.write(0);
      delay(400);
      servo10.write(140);

      Serial.println("D10 동작 완료");
    }
  }
}