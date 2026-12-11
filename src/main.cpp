#include <Arduino.h>

#include "Bluetooth.h"
#include "Commande.h"
#include "ActionsRobot.h"
#include "capteurCouleur.h"
#include "DataBase.h"
#include "DelRGB.h"
#include "LED_Flash.h"
#include "DetecteurSuiveurLigne.h"
#include "SDdriver.h"
#include "Sonar.h"
#include "SRF04Sonar.h"
#include "LibRobus.h"
#include "Pince_servo.h"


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
  setupPinceMat();
  initialiserCapteurCouleur();
  initialiserSuiveurLigne();
  reinitialiserSuiveurLigne();
  initialiserBluetooth();
  pinMode(2, INPUT);
  pinMode(3, INPUT);
  
  sonar.init(ECHO_PIN, TRIG_PIN);
  setupDELrgb();
  DELsetup();
  //CalibrationSuiveurLigne();
  //ScannerMur();
  //pince.write(angleOuvert);
  // allerPlacer("bla", "bla","2.3.2","bla");
  // allerChercher("bla", "bla","1.1.2","bla");
} 

// Reçoit une commande, la valide et renvoie le résultat à la manette.
void loop() {


  
  // Serial.print("A4:");
  // Serial.println(analogRead(A4));
  // delay(100);
  // Serial.print("A5:");
  // Serial.println(analogRead(A5));
  // delay(100);
  // Serial.print("A6:");
  // Serial.println(analogRead(A6));
  // delay(100);
  
  

  DELupdate();
  lireBluetooth();
}