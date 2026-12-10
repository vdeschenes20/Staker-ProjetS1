#include <Arduino.h>
#include "Pince_servo.h"
#include "DelRGB.h"
#include "SRF04Sonar.h"
#include "Bouton.h"

SRF04Sonar sonar;
const uint8_t ECHO_PIN = 42;
const uint8_t TRIG_PIN = 43;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  sonar.init(ECHO_PIN, TRIG_PIN);
  setupDELrgb();
  boutonInit();
}

/*void loop() {
  set_DELrgb_color(255,0,0); //rouge
  delay(1000);
  set_DELrgb_color(0,255,0); //vert
  delay(1000);
  set_DELrgb_color(0,0,255); //bleu
  delay(1000);
  set_DELrgb_color(255,255,0); //jaune
  delay(1000);
  set_DELrgb_color(0,255,255); //cyan
  delay(1000);
  set_DELrgb_color(255,0,255); //rose
  delay(1000);
  */

void loop() {
  if (toggleBouton()) {
    Serial.print("Bouton ON");
    delay(100);
  }
  if (not toggleBouton()) {
    Serial.print("Bouton OFF");
    delay(100);
  }
}