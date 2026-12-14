#include <Arduino.h>
#include "LedRing.h"

LedRing::LedRing()
  : _led(PORT0, LEDNUM) {}

void LedRing::begin() {
  _led.setpin(LEDPIN);
  Serial.println("LedRing setup completed.");
}

void LedRing::turnOff() {
  _led.setColor(0, 0, 0, 0);
  _led.show();
}

void LedRing::displayAll(int r, int g, int b) {
  _led.setColor(0, r, g, b);
  _led.show();
}

void LedRing::displayOne(int ledIndex, int r, int g, int b) {
  _led.setColorAt(ledIndex, r, g, b);
  _led.show();
}

void LedRing::displayRange(int firstLed, int lastLed, int r, int g, int b) {
  for (int i = 0; i < LEDNUM; i++) {
    bool inRange = false;

    if (firstLed <= lastLed) {
      inRange = (i >= firstLed && i <= lastLed);
    } else {
      inRange = (i >= firstLed || i <= lastLed);
    }

    if (inRange) {
      _led.setColorAt(i, r, g, b);
    } else {
      _led.setColorAt(i, 0, 0, 0);
    }
  }

  _led.show();
}

void LedRing::blinkAll(int r, int g, int b) {
  static int ledState = LOW;
  static unsigned long previousTime = 0;
  const int rate = 500;

  unsigned long currentTime = millis();

  if (currentTime - previousTime >= rate) {
    ledState = !ledState;
    previousTime = currentTime;

    ledState ? displayAll(r, g, b) : displayAll(0, 0, 0);
  }
}

void LedRing::blinkOne(int ledIndex, int r, int g, int b) {
  static int ledState = LOW;
  static unsigned long previousTime = 0;
  const int rate = 250;

  unsigned long currentTime = millis();

  if (currentTime - previousTime >= rate) {
    ledState = !ledState;
    previousTime = currentTime;

    ledState ? displayOne(ledIndex, r, g, b) : displayOne(ledIndex, 0, 0, 0);
  }
}

void LedRing::blinkRange(int firstLed, int lastLed, int r, int g, int b) {
  static int ledState = LOW;
  static unsigned long previousTime = 0;
  const int rate = 250;

  unsigned long currentTime = millis();

  if (currentTime - previousTime >= rate) {
    ledState = !ledState;
    previousTime = currentTime;

    ledState ? displayRange(firstLed, lastLed, r, g, b) : displayRange(firstLed, lastLed, 0, 0, 0);
  }
}

void LedRing::setOne(int ledIndex, int r, int g, int b) {
  _led.setColorAt(ledIndex, r, g, b);
}

void LedRing::clear() {
  for (int i = 0; i < LEDNUM; i++) {
    _led.setColorAt(i, 0, 0, 0);
  }
}

void LedRing::show() {
  _led.show();
}

void LedRing::rainbow() {
  static float j, f, k;

  for (uint8_t t = 0; t < LEDNUM; t++) {
    uint8_t red = 8 * (1 + sin(t / 2.0 + j / 4.0));
    uint8_t green = 8 * (1 + sin(t / 1.0 + f / 9.0 + 2.1));
    uint8_t blue = 8 * (1 + sin(t / 3.0 + k / 14.0 + 4.2));
    _led.setColorAt(t, red, green, blue);
  }
  _led.show();

  j += random(1, 6) / 6.0;
  f += random(1, 6) / 6.0;
  k += random(1, 6) / 6.0;
}
