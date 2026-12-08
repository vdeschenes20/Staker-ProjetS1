#include <Arduino.h>
#include <MegaServo/MegaServo.h>

const int SERVO_PIN = 10;

const int angleOuvert = 50;  // À ajuster avec nouvelle pince
const int angleFerme = 12;  // À ajuster avec nouvelle pince

extern MegaServo pince;

void setupServoPince();
