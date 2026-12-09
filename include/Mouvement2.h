#pragma once

namespace Mouvement2 {

// Les fonctions retournent false en cas d'échec ou d'interruption.
// avance() doit être appelée régulièrement pendant un même déplacement.
// tourne() et arreturgence() sont bloquantes.
bool avance(float vitesse);                         // m/s, signe = sens
bool piloter(float vitesse, float omega_deg_s);     // m/s, degrés/s (+ antihoraire/gauche)
bool tourne(float angle, float vitesse_angulaire);  // degrés, degrés/s
bool arreturgence(float distance);                   // cm
bool avanceDistance(float distance, float vitesse); // cm, m/s

void arretMouvement();  // PWM nul, sans garantie d'arrêt mécanique instantané
void desactiverPID();   // Oublie le mouvement, sans écrire aux moteurs

// Facultatif : fonction rapide retournant true si un arrêt immédiat est requis.
// Ne doit pas appeler elle-même une fonction de Mouvement2.
void definirConditionArret(bool (*condition)());

enum class Etat {
    Inactif, EnCours, Termine, ParametreInvalide, Interrompu,
    DelaiDepasse, Blocage, DistanceNonRespectee, AppelsTropEspaces
};
Etat etat();

// Dernières estimations locales; conservées après la fin jusqu'au mouvement suivant.
struct Mesures {
    float vitesseGauche;  // m/s
    float vitesseDroite;  // m/s
    float x;              // m, axe initial du robot
    float y;              // m, positif à gauche
    float angle;          // degrés, positif antihoraire
    float distanceGauche; // m, signée
    float distanceDroite; // m, signée
};
Mesures mesures();

} // namespace Mouvement2
