#include "MTi.h"

// Pin definitions
#define CS_PIN    10
#define DRDY_PIN  3
#define RESET_PIN 4

MTi mti(CS_PIN, DRDY_PIN, RESET_PIN);

void setup() {
    mti.begin();
    delay(100);
    // Use software reset
    mti.softwareReset();
    
    // Alternative: If hardware reset is used, RESET pin needs to be connected.
    // mti.hardwareReset();
}

void loop() {
    mti.update();
    mti.printData();
}