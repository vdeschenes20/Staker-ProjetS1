#pragma once

struct MesuresCapteursSuiveurLigne {
  int gauche;
  int centre;
  int droite;
};

void initialiserSuiveurLigne();
MesuresCapteursSuiveurLigne lireCapteursSuiveurLigne();
void CalibrationSuiveurLigne();
int detecterPositionRobot();
void reinitialiserSuiveurLigne();
void definirVitesseSuiveurLigne(float vitesseMs);
bool ligneCentree();
bool estAligneeLigne();
bool suivreLigne();
