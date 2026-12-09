#include "Sonar.h"

SRF04Sonar sonar;

bool mesureSonar() {
  static unsigned long dernierPingMs = 0UL;
  static bool dernierResultat = false;
  static bool aDejaMesure = false;

  const unsigned long maintenant = millis();
  if (aDejaMesure && (maintenant - dernierPingMs < 50UL)) {
    return dernierResultat;
  }
  aDejaMesure = true;
  dernierPingMs = maintenant;

  // DIST_LIMITE = 5 cm : timeout 2500 us (~43 cm) évite de bloquer le suivi de ligne
  float distance = sonar.getRange(2500UL);
  dernierResultat = (distance > 0.0f && distance <= DIST_LIMITE);
  return dernierResultat;
}

float getDistanceSonar(){
  return sonar.getRange();

}
int NbDonneesSonar = 4 ;
float getDistanceMoyenne(){
  float SommeSonar = 0;
  float Moyenne = 0;
  for (int i = 0; i < NbDonneesSonar; i++) {
    SommeSonar += sonar.getRange();
  
  }

  Moyenne = SommeSonar / NbDonneesSonar;

  Serial.println(Moyenne);
  return Moyenne;
}