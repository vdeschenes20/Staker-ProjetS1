#pragma once

#include <Arduino.h>

const uint8_t RED_PIN = 9;
const uint8_t GREEN_PIN = 11;
const uint8_t BLUE_PIN = 10;

void set_DELrgb_color(uint8_t r, uint8_t g, uint8_t b);
void setupDELrgb();