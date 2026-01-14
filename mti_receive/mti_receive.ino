#include "MTi.h"

// Uncomment to enable reset on startup
// #define RESET_ON_START

// Pin definitions
#define CS_PIN    10
#define DRDY_PIN  3
#define RESET_PIN 4

MTi mti(CS_PIN, DRDY_PIN, RESET_PIN);

void setup() {
    mti.begin();
    delay(100);
    
    #ifdef RESET_ON_START
        // Use software reset (or hardware reset)
        mti.softwareReset();
    
        // Alternative: If hardware reset is used, RESET pin needs to be connected.
        // mti.hardwareReset();
    #else
        // Skip reset, go directly to config mode
        mti.gotoConfig();
        mti.setState(STATE_WAIT_CONFIG_ACK);
    #endif
}

void loop() {
    mti.update();
    mti.printData();
}