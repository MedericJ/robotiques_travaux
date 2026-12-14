#pragma once

#define BUZZER_PIN 45

class Buzzer {
private:
  int _buzzerPin;
  
public:
  Buzzer();
  void begin();
  void bip();
  void turnOn();
  void turnOff();
};
