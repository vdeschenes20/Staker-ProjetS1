#include <Arduino.h>
#include "SRF04Sonar.h"


// put function declarations here:
const uint8_t ECHO_PIN = 30;
const uint8_t TRIG_PIN = 31;

extern SRF04Sonar sonar;

const float DistOuverture = 15; // Valeur du treshold de proximité en cm.
const float FermetureCanette = 5 ;

void mesureSonar(float p_distance, bool& ObjetDansPince, bool& DepotPret);
