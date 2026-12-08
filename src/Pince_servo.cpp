#include "Pince_servo.h"


  AccelStepper moteurmoteur(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
  Servo pince;

void setupPinceMat() {
  pince.attach(brocheServo);
  pince.write(angleOuvert);
  pinMode(ENABLE_PIN, OUTPUT);
  disableMoteur(); 
}


void enableMoteur() {
  digitalWrite(ENABLE_PIN, LOW); // LOW = driver activé
}

void disableMoteur() {
  digitalWrite(ENABLE_PIN, HIGH); // HIGH = driver désactivé
}

void faireMouvement(bool sensHoraire, float hauteur) {
    float rpm = RPM;
    float tours = hauteur/LONGUEUR_TOUR;
  if (rpm <= 0 || tours <= 0) {
    return;
  }

  enableMoteur();

  const float vitessePasParSeconde = rpm * PAS_PAR_TOUR / 60.0;
  moteur.setMaxSpeed(vitessePasParSeconde);
  moteur.setAcceleration(ACCELERATION);

  long nombreDePas = (long)(tours * PAS_PAR_TOUR);
  if (!sensHoraire) {
    nombreDePas = -nombreDePas;
  }

  moteur.move(nombreDePas);

  while (moteur.distanceToGo() != 0) {
    moteur.run();
  }

  disableMoteur(); // coupe le courant après le mouvement
}
