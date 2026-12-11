#include <Arduino.h>
#include "LED_Flash.h"

namespace {
// Attention : 22, 24, 26 sont aussi déclarées dans DelRGB.h (modifier ici si les 2 sont branchées).
const int pinsDEL[4] = {8, 9, 32, 33};

struct Phase {
  uint8_t motif1;
  uint8_t motif2;
  unsigned long duree;
  int repetitions;
};

const Phase phases[] = {
  {0b1001, 0b0110, 200, 7},
  {0b1100, 0b0000,  50, 7},
  {0b0011, 0b0000,  50, 7},
  {0b1100, 0b0000,  50, 7},
  {0b0011, 0b0000,  50, 7},
};
const int NB_PHASES = sizeof(phases) / sizeof(phases[0]);

int phaseCourante = 0;
int etape = 0;
unsigned long dernierChangement = 0;

void afficher(uint8_t motif) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(pinsDEL[i], (motif >> (3 - i)) & 1);
  }
}
} // namespace

void DELsetup() {
  for (int i = 0; i < 4; i++) {
    pinMode(pinsDEL[i], OUTPUT);
  }
  phaseCourante = 0;
  etape = 0;
  dernierChangement = millis();
  afficher(phases[0].motif1);
}

void DELupdate() {
  if (millis() - dernierChangement < phases[phaseCourante].duree) return;

  dernierChangement = millis();
  etape++;

  if (etape >= 2 * phases[phaseCourante].repetitions) { // phase finie
    etape = 0;
    phaseCourante++;
    if (phaseCourante >= NB_PHASES) phaseCourante = 0;  // recommence
  }

  const Phase& p = phases[phaseCourante];
  afficher(etape % 2 == 0 ? p.motif1 : p.motif2);
}
