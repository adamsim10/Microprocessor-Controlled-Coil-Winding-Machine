#include <Arduino.h>

void setup() {
  pinMode(PA5, OUTPUT); // Zelená LED LD2 na desce Nucleo

  Serial2.begin(115200);
  Serial2.println("STM32G491RE bezi!");
}

void loop() {
  digitalWrite(PA5, HIGH);
  Serial2.println("LED ZAP");
  delay(100);

  digitalWrite(PA5, LOW);
  Serial2.println("LED VYP");
  delay(100);
}