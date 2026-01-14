#include "MTi.h"
#include <SPI.h>

MTi::MTi(uint8_t cs, uint8_t drdy, uint8_t rst) 
    : csPin(cs), drdyPin(drdy), resetPin(rst), 
      state(STATE_IDLE), newData(false) {
    deviceId = 0;
    fwMajor = fwMinor = fwPatch = 0;
    roll = pitch = yaw = 0.0f;
}

void MTi::begin() {
    pinMode(csPin, OUTPUT);
    pinMode(drdyPin, INPUT);
    pinMode(resetPin, OUTPUT);
    
    digitalWrite(csPin, HIGH);
    digitalWrite(resetPin, LOW);
    
    SPI.begin();
    SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
    
    Serial.begin(115200);
    Serial.println(F("MTi-7 Initialized"));
}

void MTi::hardwareReset() {
    digitalWrite(resetPin, HIGH);
    delay(1);
    digitalWrite(resetPin, LOW);
    state = STATE_WAIT_WAKEUP;
    Serial.println(F("Hardware Reset"));
}

void MTi::softwareReset() {
    // Full Xbus message: FA FF 40 00 C1
    // FA = Preamble
    // FF = Bus ID (Master device)
    // 40 = Message ID (Reset)
    // 00 = Length (0 bytes payload)
    // C1 = Checksum
    
    sendXbusMessage(XMID_Reset);
    state = STATE_WAIT_WAKEUP;
    Serial.println(F("Software Reset"));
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

void MTi::requestDeviceId() {
    sendXbusMessage(XMID_ReqDid);
    Serial.println(F("Request DeviceID"));
}

void MTi::requestFirmwareVersion() {
    sendXbusMessage(XMID_ReqFirmwareRevision);
    Serial.println(F("Request Firmware"));
}

void MTi::gotoConfig() {
    sendXbusMessage(XMID_GotoConfig);
    Serial.println(F("Goto Config"));
}

void MTi::gotoMeasurement() {
    sendXbusMessage(XMID_GotoMeasurement);
    Serial.println(F("Goto Measurement"));
}

void MTi::configureOutput() {
    Xbus::createMessage(txBuffer, XMID_SetOutputConfig, 4);
    uint8_t* payload = (uint8_t*)Xbus::getPayload(txBuffer);
    payload[0] = 0x20; // Euler angles
    payload[1] = 0x30;
    payload[2] = 0x00; // 10 Hz
    payload[3] = 0x0A;
    Xbus::insertChecksum(txBuffer);
    
    uint8_t spiBuffer[32];
    uint16_t len = Xbus::createRawSpiMessage(spiBuffer, txBuffer);
    
    digitalWrite(csPin, LOW);
    delayMicroseconds(4);
    SPI.transfer(spiBuffer, len);
    delayMicroseconds(4);
    digitalWrite(csPin, HIGH);
    
    Serial.println(F("Configure Output"));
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
            // After reset ack, device will send wakeup
            break;
            
        case XMID_GotoConfigAck:
            Serial.println(F("Got ConfigAck"));
            if (state == STATE_WAIT_CONFIG_ACK) {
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
            Serial.println(F("Measuring Started"));
            state = STATE_MEASURING;
            break;
            
        case XMID_MtData2:
            if (Xbus::parseMTData2Euler(msg, roll, pitch, yaw)) {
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
        Serial.print(F("R:"));
        Serial.print(roll, 2);
        Serial.print(F(" P:"));
        Serial.print(pitch, 2);
        Serial.print(F(" Y:"));
        Serial.println(yaw, 2);
        newData = false;
    }
}