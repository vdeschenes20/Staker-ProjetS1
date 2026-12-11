#include "Pince_servo.h"


  AccelStepper moteur(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
  Servo pince;

void setupPinceMat() {
  pince.attach(brocheServo);
  pince.write(angleOuvert);
  pinMode(ENABLE_PIN, OUTPUT);
  miseazero();
  faireMouvement(true, 0.06f);
  disableMoteur(); 
}

void miseazero(){

  const float VITESSE_CALIB = MAX_RPM_CALBRATION * PAS_MOTEUR_PAR_TOUR / 60.0f;


  pinMode(LIMIT_PIN, INPUT);
  enableMoteur();
  moteur.setMaxSpeed(VITESSE_CALIB);
  moteur.setAcceleration(ACCELERATION);
  

  while(digitalRead(LIMIT_PIN) == HIGH){
    moteur.move(100);
    while (moteur.distanceToGo() != 0) {
    moteur.run();
    }
  }
  moteur.move(-100);
    while (moteur.distanceToGo() != 0) {
    moteur.run();
    }

  // moteur.setMaxSpeed(0.5 * VITESSE_CALIB);
  while(digitalRead(LIMIT_PIN) == HIGH){
    moteur.move(10);
    while (moteur.distanceToGo() != 0) {
    moteur.run();
    }
  }
  moteur.move(-100);
    while (moteur.distanceToGo() != 0) {
    moteur.run();
    }

}

void enableMoteur() {
  digitalWrite(ENABLE_PIN, LOW); // LOW = driver activé
}

void disableMoteur() {
  digitalWrite(ENABLE_PIN, HIGH); // HIGH = driver désactivé
}

static bool mouvementPinceActif = false;

void demarrerMouvement(bool sensHoraire, float hauteur) {
  sensHoraire = !sensHoraire;
  float rpm = RPM;
  float tours = hauteur / LONGUEUR_TOUR;
  if (rpm <= 0 || tours <= 0) {
    return;
  }

  enableMoteur();

  const float vitessePasParSeconde = rpm * PAS_PAR_TOUR / 60.0f;
  moteur.setMaxSpeed(vitessePasParSeconde);
  moteur.setAcceleration(ACCELERATION);

  long nombreDePas = (long)(tours * PAS_PAR_TOUR);
  if (!sensHoraire) {
    nombreDePas = -nombreDePas;
  }

  moteur.move(nombreDePas);
  mouvementPinceActif = true;
}

bool majMouvementPince() {
  if (!mouvementPinceActif) {
    return false;
  }
  // Sécurité : si la pince descend (pas positifs) et touche la limit switch, arrêt immédiat
  if (moteur.distanceToGo() > 0 && digitalRead(LIMIT_PIN) == LOW) {
    moteur.setCurrentPosition(0);
    disableMoteur();
    mouvementPinceActif = false;
    return false;
  }
  if (moteur.distanceToGo() != 0) {
    moteur.run();
    return true;
  }
  disableMoteur(); // coupe le courant après le mouvement
  mouvementPinceActif = false;
  return false;
}

void finirMouvementPince() {
  while (majMouvementPince()) {
  }
}

void faireMouvement(bool sensHoraire, float hauteur) {
  demarrerMouvement(sensHoraire, hauteur);
  finirMouvementPince();
}

void ouvrirPinceDoucement() {
  // 1. Entrouvrir légèrement pour relâcher la canette tout en la gardant droite
  pince.write(angleEntrouvert);
  delay(800);

  // 2. Ouvrir progressivement jusqu'à l'ouverture complète
  for (int angle = angleEntrouvert + 1; angle <= angleOuvert; angle++) {
    pince.write(angle);
    delay(25);
  }
}
