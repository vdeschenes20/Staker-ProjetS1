#pragma once

#include <Arduino.h>

const uint8_t RED_PIN = 22;
const uint8_t GREEN_PIN = 26;
const uint8_t BLUE_PIN = 24;

/*
    Rouge = (255, 0, 0);
    Vert = (0, 255, 0);
    Bleu = (0, 0, 255);
    Jaune = (255, 255, 0);
    Cyan = (0, 255, 255);
    Rose = (255, 0, 255);
    Blanc = (255, 255, 255);
*/

void set_DELrgb_color(uint8_t r, uint8_t g, uint8_t b);
void switch_DELrgb(bool etat, uint8_t r, uint8_t g, uint8_t b);
void setupDELrgb();