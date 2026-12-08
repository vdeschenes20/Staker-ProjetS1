#include "Sonar.h"

SRF04Sonar sonar;

bool mesureSonar() {
  float distance = sonar.getRange();
  
  if (distance > 0 && distance <= DIST_LIMITE) return true;
  // if (!p_presenceObjet && distance > 0 && distance <= DIST_LIMITE) return true;
  // else if (p_presenceObjet && (distance == 0 || distance > DIST_LIMITE)) return false;
  else return false;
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