#include "DelRGB.h"

void setupDELrgb() {

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);

  //Flash 2x vert au départ
  //flash_DELrgb_color(0, 255, 0);
  delay(200);
  flash_DELrgb_color(0, 255, 0);
  set_DELrgb_color(255,255,255);
}

void set_DELrgb_color(uint8_t r, uint8_t g, uint8_t b) {
  r = 255 - r;
  g = 255 - g;
  b = 255 - b;
  analogWrite(RED_PIN, r);
  analogWrite(GREEN_PIN, g);
  analogWrite(BLUE_PIN, b);
}

void flash_DELrgb_color(uint8_t r, uint8_t g, uint8_t b) {
  set_DELrgb_color(r, g, b);
  delay(200);
  set_DELrgb_color(0, 0, 0);
}