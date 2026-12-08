#include "ServoPince.h"

MegaServo pince;

void setupServoPince() {
    pince.attach(SERVO_PIN);
    pince.write(angleOuvert);
}
