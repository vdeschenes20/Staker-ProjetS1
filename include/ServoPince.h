#include <Arduino.h>
#include <Servo.h>

const int SERVO_PIN = 7;

const int angleOuvert = 90;  // À ajuster avec nouvelle pince
const int angleFerme = 60;  // À ajuster avec nouvelle pince

extern Servo pince;

void setupServoPince();