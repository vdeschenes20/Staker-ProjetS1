#include <Arduino.h>

#include "Bluetooth.h"
#include "Commande.h"
#include "ActionsRobot.h"
#include "capteurCouleur.h"
#include "DataBase.h"
#include "DelRGB.h"
#include "DetecteurSuiveurLigne.h"
#include "SDdriver.h"
#include "Sonar.h"
#include "SRF04Sonar.h"
#include "LibRobus.h"


// Variables d'origine. Les compteurs restent disponibles pour les essais D2/D3.
Commande commande;
int nb = 0;
int nb2 = 25;


// Démarre le journal USB et le lecteur de commandes du HC-05.
// Bluetooth.cpp configure Serial2. Éviter BluetoothInit() de LibRobus,
// qui reconfigure Serial2 à un autre débit.
void setup() {
  BoardInit();
  Serial.begin(9600);
  initialiserCapteurCouleur();
<<<<<<< HEAD

  
=======
>>>>>>> 26ca99210378cf6871407e9b551ac9dd53a8cab3
  initialiserSuiveurLigne();
  reinitialiserSuiveurLigne();

  initialiserBluetooth();
  pinMode(2, INPUT);
  pinMode(3, INPUT);
  
  sonar.init(ECHO_PIN, TRIG_PIN);
  setupDELrgb();

  Serial.begin(9600);
allerACoord("1.1.1");
laisserObjet("1.1.1");
retour("1.1.1");
}

// Reçoit une commande, la valide et renvoie le résultat à la manette.
void loop() {
  //lireBluetooth();
}