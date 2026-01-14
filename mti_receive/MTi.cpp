#include "MTi.h"
#include <SPI.h>

MTi::MTi(uint8_t cs, uint8_t drdy, uint8_t rst) 
    : csPin(cs), drdyPin(drdy), resetPin(rst), 
      state(STATE_IDLE), newData(false) {
    deviceId = 0;
    fwMajor = fwMinor = fwPatch = 0;
    productCode[0] = '\0';
}

void MTi::begin() {
    pinMode(csPin, OUTPUT);
    pinMode(drdyPin, INPUT);
    pinMode(resetPin, OUTPUT);
    
    digitalWrite(csPin, HIGH);
    digitalWrite(resetPin, LOW);
    
    SPI.begin();
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    
    Serial.begin(115200);
    Serial.println(F("MTi Initialized"));
}

void MTi::hardwareReset() {
    Serial.println(F("Hardware Reset"));
    
    digitalWrite(resetPin, HIGH);
    delay(1);
    digitalWrite(resetPin, LOW);
    
    state = STATE_WAIT_WAKEUP;
    delay(100); // Wait for device boot
}

void MTi::softwareReset() {
    Serial.println(F("Software Reset"));
    sendXbusMessage(XMID_Reset);
    state = STATE_WAIT_WAKEUP;
    delay(100);
}

bool MTi::dataReady() {
    return digitalRead(drdyPin) == HIGH;
}

void MTi::sendXbusMessage(uint8_t mid, uint16_t payloadLen) {
    Xbus::createMessage(txBuffer, mid, payloadLen);
    Xbus::insertChecksum(txBuffer);
    
    uint8_t spiBuffer[32];
    uint16_t len = Xbus::createRawSpiMessage(spiBuffer, txBuffer);
    
    digitalWrite(csPin, LOW);
    delayMicroseconds(4);
    SPI.transfer(spiBuffer, len);
    delayMicroseconds(4);
    digitalWrite(csPin, HIGH);
}

void MTi::requestProductCode() {
    Serial.println(F("Request Product Code"));
    sendXbusMessage(XMID_ReqProductCode);
}

void MTi::requestDeviceId() {
    Serial.println(F("Request DeviceID"));
    sendXbusMessage(XMID_ReqDid);
}

void MTi::requestFirmwareVersion() {
    Serial.println(F("Request Firmware"));
    sendXbusMessage(XMID_ReqFirmwareRevision);
}

void MTi::gotoConfig() {
    Serial.println(F("Goto Config"));
    sendXbusMessage(XMID_GotoConfig);
}

void MTi::gotoMeasurement() {
    Serial.println(F("Goto Measurement"));
    sendXbusMessage(XMID_GotoMeasurement);
}

void MTi::configureOutput() {
    Serial.println(F("Configure Output"));
    
    // Message: FA FF C0 0C 20 30 00 0A 50 42 00 0A 50 22 00 0A C3
    // Payload length: 12 bytes (0x0C)
    // Data items:
    //   - Euler Angles (0x2030) at 10Hz (0x000A)
    //   - LatLon FP1632 (0x5042) at 10Hz (0x000A)
    //   - Altitude FP1632 (0x5022) at 10Hz (0x000A)
    
    Xbus::createMessage(txBuffer, XMID_SetOutputConfig, 12);
    uint8_t* payload = (uint8_t*)Xbus::getPayload(txBuffer);
    
    // Euler Angles (0x2030) at 10Hz (0x000A)
    payload[0] = 0x20;
    payload[1] = 0x30;
    payload[2] = 0x00; 
    payload[3] = 0x0A;
    
    // LatLon FP1632 (0x5042) at 10Hz (0x000A)
    payload[4] = 0x50;
    payload[5] = 0x42;
    payload[6] = 0x00;
    payload[7] = 0x0A;
    
    // Altitude FP1632 (0x5022) at 10Hz (0x000A)
    payload[8] = 0x50;
    payload[9] = 0x22;
    payload[10] = 0x00;
    payload[11] = 0x0A;
    
    Xbus::insertChecksum(txBuffer);
    
    uint8_t spiBuffer[32];
    uint16_t len = Xbus::createRawSpiMessage(spiBuffer, txBuffer);
    
    digitalWrite(csPin, LOW);
    delayMicroseconds(4);
    SPI.transfer(spiBuffer, len);
    delayMicroseconds(4);
    digitalWrite(csPin, HIGH);
}

void MTi::setNoRotation(uint16_t durationSeconds) {
    Serial.print(F("Set No Rotation: "));
    Serial.print(durationSeconds);
    Serial.println(F(" seconds"));
    
    Xbus::createMessage(txBuffer, XMID_SetNoRotation, 2);
    uint8_t* payload = (uint8_t*)Xbus::getPayload(txBuffer);
    payload[0] = (durationSeconds >> 8) & 0xFF; // High byte
    payload[1] = durationSeconds & 0xFF;         // Low byte
    Xbus::insertChecksum(txBuffer);
    
    uint8_t spiBuffer[32];
    uint16_t len = Xbus::createRawSpiMessage(spiBuffer, txBuffer);
    
    digitalWrite(csPin, LOW);
    delayMicroseconds(4);
    SPI.transfer(spiBuffer, len);
    delayMicroseconds(4);
    digitalWrite(csPin, HIGH);
}

void MTi::readMessages() {
    uint16_t notifSize, measSize;
    Xbus::readPipeStatus(notifSize, measSize, csPin);
    
    if (notifSize > 0 && notifSize < 64) {
        Xbus::readPipe(&rxBuffer[2], notifSize, XBUS_NOTIFICATION_PIPE, csPin);
        rxBuffer[0] = XBUS_PREAMBLE;
        rxBuffer[1] = XBUS_MASTERDEVICE;
        handleMessage(rxBuffer);
    }
    
    if (measSize > 0 && measSize < 64) {
        Xbus::readPipe(&rxBuffer[2], measSize, XBUS_MEASUREMENT_PIPE, csPin);
        rxBuffer[0] = XBUS_PREAMBLE;
        rxBuffer[1] = XBUS_MASTERDEVICE;
        handleMessage(rxBuffer);
    }
}

void MTi::handleMessage(const uint8_t* msg) {
    if (!Xbus::checkPreamble(msg)) {
        return;
    }
    
    uint8_t mid = Xbus::getMessageId(msg);
    
    switch (mid) {
        case XMID_Wakeup:
            Serial.println(F("Got Wakeup"));
            if (state == STATE_WAIT_WAKEUP) {
                gotoConfig();
                state = STATE_WAIT_CONFIG_ACK;
            }
            break;
            
        case XMID_ResetAck:
            Serial.println(F("Got ResetAck"));
            break;
            
        case XMID_GotoConfigAck:
            Serial.println(F("Got ConfigAck"));
            if (state == STATE_WAIT_CONFIG_ACK) {
                requestProductCode();
                state = STATE_WAIT_PRODUCT_CODE;
            }
            break;
            
        case XMID_ProductCode:
            if (Xbus::parseProductCode(msg, productCode, sizeof(productCode))) {
                Serial.print(F("Product Code: "));
                Serial.println(productCode);
            }
            if (state == STATE_WAIT_PRODUCT_CODE) {
                requestDeviceId();
                state = STATE_WAIT_DEVICE_ID;
            }
            break;
            
        case XMID_DeviceId: {
            const uint8_t* payload = Xbus::getPayload(msg);
            deviceId = ((uint32_t)payload[0] << 24) | 
                      ((uint32_t)payload[1] << 16) |
                      ((uint32_t)payload[2] << 8) | 
                      payload[3];
            Serial.print(F("DeviceID: 0x"));
            Serial.println(deviceId, HEX);
            if (state == STATE_WAIT_DEVICE_ID) {
                requestFirmwareVersion();
                state = STATE_WAIT_FIRMWARE;
            }
            break;
        }
            
        case XMID_FirmwareRevision: {
            const uint8_t* payload = Xbus::getPayload(msg);
            fwMajor = payload[0];
            fwMinor = payload[1];
            fwPatch = payload[2];
            Serial.print(F("Firmware: "));
            Serial.print(fwMajor);
            Serial.print('.');
            Serial.print(fwMinor);
            Serial.print('.');
            Serial.println(fwPatch);
            if (state == STATE_WAIT_FIRMWARE) {
                configureOutput();
                state = STATE_WAIT_OUTPUT_CONFIG;
            }
            break;
        }
            
        case XMID_OutputConfig:
            Serial.println(F("Output Configured"));
            if (state == STATE_WAIT_OUTPUT_CONFIG) {
                gotoMeasurement();
                state = STATE_WAIT_MEASUREMENT_ACK;
            }
            break;
            
        case XMID_GotoMeasurementAck:
            Serial.println(F("Measurement Mode"));
            if (state == STATE_WAIT_MEASUREMENT_ACK) {
                setNoRotation(3); // 3 seconds by default
                state = STATE_WAIT_SETNOROTATION_ACK;
            }
            break;
            
        case XMID_SetNoRotationAck:
            Serial.println(F("Got SetNoRotationAck"));
            if (state == STATE_WAIT_SETNOROTATION_ACK) {
                Serial.println(F("Measuring Started"));
                state = STATE_MEASURING;
            }
            break;
            
        case XMID_MtData2:
            if (Xbus::parseMTData2(msg, sensorData)) {
                newData = true;
            }
            break;
    }
}

void MTi::update() {
    if (dataReady()) {
        readMessages();
    }
}

void MTi::printData() {
    if (newData && state == STATE_MEASURING) {
        // Print format: R:-165.61 P:64.23 Y:-166.95 Lat: 31.1234567 Lon: 121.1234567 Alt: 10.1234567
        
        // Print Euler angles if available
        if (sensorData.hasEulerAngles) {
        Serial.print(F("R:"));
            Serial.print(sensorData.eulerAngles.roll, 2);
        Serial.print(F(" P:"));
            Serial.print(sensorData.eulerAngles.pitch, 2);
        Serial.print(F(" Y:"));
            Serial.print(sensorData.eulerAngles.yaw, 2);
        }
        
        // Print GPS position if available
        if (sensorData.hasLatLon) {
            Serial.print(F(" Lat:"));
            Serial.print(sensorData.latLon.latitude, 12);
            Serial.print(F(" Lon:"));
            Serial.print(sensorData.latLon.longitude, 12);
        }
        
        // Print altitude if available
        if (sensorData.hasAltitudeEllipsoid) {
            Serial.print(F(" Alt:"));
            Serial.print(sensorData.altitudeEllipsoid, 12);
        }
        
        Serial.println();
        newData = false;
    }
}