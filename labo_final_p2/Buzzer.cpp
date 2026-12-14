#include <Arduino.h>
#include "Buzzer.h"

Buzzer::Buzzer()
  : _buzzerPin(BUZZER_PIN) {}

void Buzzer::begin() {
  pinMode(BUZZER_PIN, OUTPUT);
  Serial.println("Buzzer setup completed.");
}

void Buzzer::bip() {
  static bool on = true;
  static long int lastBip = 0;
  const int delay = 250;

  unsigned long currentTime = millis();

  if (currentTime - lastBip >= delay) {
    lastBip = currentTime;
    on = !on;
  }

  on ? turnOn() : turnOff();
}

void Buzzer::turnOn() {
  analogWrite(BUZZER_PIN, 127);
}

void Buzzer::turnOff() {
  analogWrite(BUZZER_PIN, 0);
}
