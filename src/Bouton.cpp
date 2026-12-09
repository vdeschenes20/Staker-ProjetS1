#include "Bouton.h"
#include <Arduino.h>

bool etatBouton = false; // non-activé au départ
bool dernierEtatBouton = true;

void boutonInit() {
    pinMode(BOUTON_STOP_PIN, INPUT);
}

bool toggleBouton() {
    bool lecture = digitalRead(BOUTON_STOP_PIN);
    if (lecture && !dernierEtatBouton) {
        dernierEtatBouton = true;
        etatBouton = !etatBouton;
    }
    if (!lecture && dernierEtatBouton) {
        dernierEtatBouton = false;
    }

    return etatBouton;
}
