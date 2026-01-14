#ifndef MTI_H
#define MTI_H

#include <Arduino.h>
#include "Xbus.h"

enum MTiState {
    STATE_IDLE,
    STATE_WAIT_WAKEUP,
    STATE_WAIT_CONFIG_ACK,
    STATE_WAIT_PRODUCT_CODE,
    STATE_WAIT_DEVICE_ID,
    STATE_WAIT_FIRMWARE,
    STATE_WAIT_OUTPUT_CONFIG,
    STATE_WAIT_MEASUREMENT_ACK,
    STATE_WAIT_SETNOROTATION_ACK,
    STATE_MEASURING
};

class MTi {
public:
    MTi(uint8_t csPin, uint8_t drdyPin, uint8_t resetPin);
    
    void begin();
    void hardwareReset();  // Physical reset via GPIO pin
    void softwareReset();  // Software reset via Xbus message
    
    // State machine
    void update();
    MTiState getState() { return state; }
    void setState(MTiState newState) { state = newState; }
    
    // Message sending
    void requestProductCode();
    void requestDeviceId();
    void requestFirmwareVersion();
    void gotoConfig();
    void gotoMeasurement();
    void configureOutput();
    void configureOutputCustom(const uint16_t* dataItems, uint8_t numItems, uint16_t outputRate);
    void setNoRotation(uint16_t durationSeconds);
    
    // Data reading
    bool dataReady();
    void readMessages();
    void printData();
    
private:
    uint8_t csPin, drdyPin, resetPin;
    MTiState state;
    
    uint8_t txBuffer[128];  // Increased size for longer config messages
    uint8_t rxBuffer[64];
    
    uint32_t deviceId;
    uint8_t fwMajor, fwMinor, fwPatch;
    char productCode[32];
    
    // Sensor data
    SensorData sensorData;
    bool newData;
    
    void sendXbusMessage(uint8_t mid, uint16_t payloadLen = 0);
    void handleMessage(const uint8_t* msg);
};

#endif