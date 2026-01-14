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
    
    uint8_t spiBuffer[128];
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
    Serial.println(F("Configure Output (Full)"));
    
    // Configure comprehensive output at 10Hz
    // Don't configure over 64 bytes
    const uint16_t dataItems[] = {
        // XDI::PACKET_COUNTER,
        // XDI::SAMPLE_TIME_FINE,
        // XDI::UTC_TIME,
        // XDI::TEMPERATURE,
        XDI::EULER_ANGLES,
        // XDI::ACCELERATION,
        // XDI::RATE_OF_TURN,
        // XDI::MAGNETIC_FIELD,
        // XDI::STATUS_WORD,
        // XDI::BAROMETRIC_PRESSURE,
        XDI::LAT_LON,
        XDI::ALTITUDE_ELLIPSOID,
        XDI::VELOCITY_XYZ
    };
    
    uint8_t numItems = sizeof(dataItems) / sizeof(dataItems[0]);
    uint16_t outputRate = 10; // 10Hz
    
    configureOutputCustom(dataItems, numItems, outputRate);
}

void MTi::configureOutputCustom(const uint16_t* dataItems, uint8_t numItems, uint16_t outputRate) {
    Serial.print(F("Configure Output: "));
    Serial.print(numItems);
    Serial.print(F(" items @ "));
    Serial.print(outputRate);
    Serial.println(F("Hz"));
    
    uint16_t payloadLen = numItems * 4; // Each item: 2 bytes XDI + 2 bytes rate
    
    if (payloadLen > 100) {
        Serial.println(F("ERROR: Too many items"));
        return;
    }
    
    Xbus::createMessage(txBuffer, XMID_SetOutputConfig, payloadLen);
    uint8_t* payload = (uint8_t*)Xbus::getPayload(txBuffer);
    
    uint16_t idx = 0;
    for (uint8_t i = 0; i < numItems; i++) {
        // XDI (2 bytes, big-endian)
        payload[idx++] = (dataItems[i] >> 8) & 0xFF;
        payload[idx++] = dataItems[i] & 0xFF;
        
        // Output rate (2 bytes, big-endian)
        payload[idx++] = (outputRate >> 8) & 0xFF;
        payload[idx++] = outputRate & 0xFF;
    }
    
    Xbus::insertChecksum(txBuffer);
    
    uint8_t spiBuffer[128];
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
        // Print comprehensive sensor data
        
        // Packet counter
        if (sensorData.hasPacketCounter) {
            Serial.print(F("No:"));
            Serial.print(sensorData.packetCounter);
        }
        
        // Euler angles
        if (sensorData.hasEulerAngles) {
            Serial.print(F(" R:"));
            Serial.print(sensorData.eulerAngles.roll, 2);
            Serial.print(F(" P:"));
            Serial.print(sensorData.eulerAngles.pitch, 2);
            Serial.print(F(" Y:"));
            Serial.print(sensorData.eulerAngles.yaw, 2);
        }
        
        // Quaternion
        if (sensorData.hasQuaternion) {
            Serial.print(F(" Q:"));
            Serial.print(sensorData.quaternion.q0, 3);
            Serial.print(F(","));
            Serial.print(sensorData.quaternion.q1, 3);
            Serial.print(F(","));
            Serial.print(sensorData.quaternion.q2, 3);
            Serial.print(F(","));
            Serial.print(sensorData.quaternion.q3, 3);
        }
        
        // Acceleration
        if (sensorData.hasAcceleration) {
            Serial.print(F(" Acc:"));
            Serial.print(sensorData.acceleration.accX, 2);
            Serial.print(F(","));
            Serial.print(sensorData.acceleration.accY, 2);
            Serial.print(F(","));
            Serial.print(sensorData.acceleration.accZ, 2);
        }
        
        // Rate of turn (gyro)
        if (sensorData.hasRateOfTurn) {
            Serial.print(F(" Gyr:"));
            Serial.print(sensorData.rateOfTurn.gyrX, 2);
            Serial.print(F(","));
            Serial.print(sensorData.rateOfTurn.gyrY, 2);
            Serial.print(F(","));
            Serial.print(sensorData.rateOfTurn.gyrZ, 2);
        }
        
        // Magnetic field
        if (sensorData.hasMagneticField) {
            Serial.print(F(" Mag:"));
            Serial.print(sensorData.magneticField.magX, 2);
            Serial.print(F(","));
            Serial.print(sensorData.magneticField.magY, 2);
            Serial.print(F(","));
            Serial.print(sensorData.magneticField.magZ, 2);
        }
        
        // GPS position
        if (sensorData.hasLatLon) {
            Serial.print(F(" Lat:"));
            Serial.print(sensorData.latLon.latitude, 7);
            Serial.print(F(" Lon:"));
            Serial.print(sensorData.latLon.longitude, 7);
        }
        
        // Altitude
        if (sensorData.hasAltitudeEllipsoid) {
            Serial.print(F(" Alt:"));
            Serial.print(sensorData.altitudeEllipsoid, 2);
        }
        
        // Velocity
        if (sensorData.hasVelocityXYZ) {
            Serial.print(F(" Vel:"));
            Serial.print(sensorData.velocityXYZ.velX, 2);
            Serial.print(F(","));
            Serial.print(sensorData.velocityXYZ.velY, 2);
            Serial.print(F(","));
            Serial.print(sensorData.velocityXYZ.velZ, 2);
        }
        
        // Temperature
        if (sensorData.hasTemperature) {
            Serial.print(F(" Temp:"));
            Serial.print(sensorData.temperature, 1);
        }
        
        // Barometric pressure
        if (sensorData.hasBarometricPressure) {
            Serial.print(F(" Press:"));
            Serial.print(sensorData.barometricPressure);
        }
        
        // UTC Time
        if (sensorData.hasUtcTime) {
            Serial.print(F(" UTC:"));
            Serial.print(sensorData.utcTime.year);
            Serial.print(F("-"));
            if (sensorData.utcTime.month < 10) Serial.print('0');
            Serial.print(sensorData.utcTime.month);
            Serial.print(F("-"));
            if (sensorData.utcTime.day < 10) Serial.print('0');
            Serial.print(sensorData.utcTime.day);
            Serial.print(F(" "));
            if (sensorData.utcTime.hour < 10) Serial.print('0');
            Serial.print(sensorData.utcTime.hour);
            Serial.print(F(":"));
            if (sensorData.utcTime.minute < 10) Serial.print('0');
            Serial.print(sensorData.utcTime.minute);
            Serial.print(F(":"));
            if (sensorData.utcTime.second < 10) Serial.print('0');
            Serial.print(sensorData.utcTime.second);
        }
        
        Serial.println();
        newData = false;
    }
}