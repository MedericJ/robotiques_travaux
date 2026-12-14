#pragma once
#include <MeRGBLed.h>

#define LEDNUM 12
#define LEDPIN 44
#define RINGALLLEDS 0

class LedRing {
private:
  MeRGBLed _led;
  int _firstLed;
  int _lastLed;
  int _ledIndex;
  
public:
  LedRing();
  void begin();
  void turnOff();
  void displayAll(int r, int g, int b);
  void displayOne(int _ledIndex, int r, int g, int b);
  void displayRange(int _firstLed, int _lastLed, int r, int g, int b);
  void blinkAll(int r, int g, int b);
  void blinkOne(int _ledIndex, int r, int g, int b);
  void blinkRange(int _firstLed, int _lastLed, int r, int g, int b);
  void rainbow();

  // Composition de l'anneau sans rafraîchir à chaque LED (index 0 à 11)
  void setOne(int ledIndex, int r, int g, int b);
  void clear();
  void show();
};
