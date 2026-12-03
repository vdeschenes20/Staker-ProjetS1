#include <Arduino.h>
#include <Servo.h>
#include "Sonar.h"
#include "DelRGB.h"
#include "SRF04Sonar.h"
#include "ServoPince.h"

SRF04Sonar sonar;
Servo pince;
bool ObjetDansPince = false;
bool DepotPret = false;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);

  sonar.init(ECHO_PIN, TRIG_PIN);
  //setupDELrgb();
  setupServoPince();
}

void loop() {
  // put your main code here, to run repeatedly:
  float distance = sonar.getRange();
  Serial.println(distance);
  mesureSonar(distance, ObjetDansPince, DepotPret);
  delay(100);
}