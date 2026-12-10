#pragma once


/*
 * Projet Stack3r | Équipe P13
 * ActionsRobot.cpp | Intégration du déplacement et de la pince
 */

#include <Arduino.h>
#include "Bluetooth.h"
#include "Commande.h"
#include "capteurCouleur.h"
#include "ActionsRobot.h"
#include "DataBase.h"
#include "DelRGB.h"
#include "DetecteurSuiveurLigne.h"
#include "SDdriver.h"
#include "Sonar.h"
#include "SRF04Sonar.h"
#include "LibRobus.h"
#include "Mouvement.h"
#include "Mouvement2.h"


const float DISTANCE_CRITIQUE_MUR_SONAR = 6.95f;
//const float DISTANCE_MUR_LIGNE = 10.0f;
const float HAUTEURS[2] = {0.0f, 0.168f};
const float GAP_CANNETTE_ETAGERE = 0.020f;
static unsigned long delaiDetection = 6000UL;
const float AngleScan = 30; 
extern float MurMinDist;
extern float PositionMin;
extern float AngleParcouru;
extern bool okBluetooth;
extern bool okBouton;
// La base valide la case avant l'appel. Position : colonne,rang,hauteur.
// Numéro : texte, par exemple "001". "---" signifie aucun numéro.
// État : "1" = placé.
// En mode réel, retourner true après confirmation physique, false si échec.
// Le CSV est modifié seulement après true.
// Pour un trajet long, prévoir une machine à états pour continuer à lire
// la manette et l'arrêt. Ces fonctions synchrones servent au test.

bool allerPlacer(const String& numero, const String& type, const String& position,
                 const String& etat);
bool allerChercher(const String& numero, const String& type, const String& position,
                   const String& etat);


void laisserObjet(const String& position);
void prendreObjet(const String& position);
void ScannerMur();

void arretObstacle();

void allerACoord(const String& position);
void retour(const String& position);


int getRangee(const String& p_position);
int getBaie(const String& p_position);
int getNiveau(const String& p_position);
