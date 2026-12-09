#ifndef PINCE_SERVO_H
#define PINCE_SERVO_H


#include <Servo.h>
#include <Arduino.h>
#include <AccelStepper.h>



const int brocheServo = 4;
const int angleOuvert = 50;   // À ajuster selon votre pince
const int angleFerme = 12;     // À ajuster selon votre pince

const byte STEP_PIN   = 46;
const byte DIR_PIN    = 47;
const byte ENABLE_PIN = 49;

// À adapter au moteur et au réglage des broches MS1/MS2/MS3.
const long PAS_MOTEUR_PAR_TOUR = 100; // moteur 1,8°
const float LONGUEUR_TOUR = 0.004f;
const float RPM = 120.0f;

const int MICRO_PAS = 1;              // 1, 2, 4, 8 ou 16
const long PAS_PAR_TOUR = PAS_MOTEUR_PAR_TOUR * MICRO_PAS;

const float ACCELERATION = 400.0; // pas/s²

const int LIMIT_PIN = 44;
const int LIMIT_POWER = 45;
const float MAX_RPM_CALBRATION = 120.0f;


extern Servo pince;
extern AccelStepper moteur;


void setupPinceMat();
void enableMoteur();
void disableMoteur();
void faireMouvement(bool sensHoraire, float hauteur);
void miseazero();


#endif