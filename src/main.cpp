#include <Arduino.h>
#include "Pince_servo.h"


void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);

  setupPinceMat();
}

void loop() {
  
  faireMouvement(true, 0.2f); 
  pince.write(angleFerme);
  delay(1000);
  faireMouvement(false, 0.2f);
  pince.write(angleOuvert);
  delay(1000);
  faireMouvement(true, 0.015f);
  delay(1000);
  faireMouvement(false, 0.002f);

}