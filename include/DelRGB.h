#pragma once

#include <Arduino.h>

const uint8_t RED_PIN = 22;
const uint8_t GREEN_PIN = 26;
const uint8_t BLUE_PIN = 24;

void set_DELrgb_color(uint8_t r, uint8_t g, uint8_t b);
void flash_DELrgb_color(uint8_t r, uint8_t g, uint8_t b);
void setupDELrgb();