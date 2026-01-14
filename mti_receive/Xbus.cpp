#include "Xbus.h"
#include <SPI.h>

bool Xbus::checkPreamble(const uint8_t* msg) {
    return msg[0] == XBUS_PREAMBLE;
}

uint8_t Xbus::getMessageId(const uint8_t* msg) {
    return msg[2];
}

uint16_t Xbus::getPayloadLength(const uint8_t* msg) {
    uint8_t len = msg[3];
    if (len != XBUS_EXTENDED_LENGTH) {
        return len;
    }
    return (msg[4] << 8) | msg[5];
}

const uint8_t* Xbus::getPayload(const uint8_t* msg) {
    return (msg[3] == XBUS_EXTENDED_LENGTH) ? &msg[6] : &msg[4];
}

uint8_t* Xbus::getPayloadPtr(uint8_t* msg) {
    return (msg[3] == XBUS_EXTENDED_LENGTH) ? &msg[6] : &msg[4];
}

void Xbus::createMessage(uint8_t* buffer, uint8_t mid, uint16_t len) {
    buffer[0] = XBUS_PREAMBLE;
    buffer[1] = XBUS_MASTERDEVICE;
    buffer[2] = mid;
    
    if (len < XBUS_EXTENDED_LENGTH) {
        buffer[3] = len;
    } else {
        buffer[3] = XBUS_EXTENDED_LENGTH;
        buffer[4] = len >> 8;
        buffer[5] = len & 0xFF;
    }
}

void Xbus::insertChecksum(uint8_t* msg) {
    uint16_t len = getPayloadLength(msg);
    uint16_t totalLen = (msg[3] == XBUS_EXTENDED_LENGTH) ? len + 7 : len + 5;
    
    uint8_t checksum = 0;
    for (uint16_t i = 1; i < totalLen - 1; i++) {
        checksum -= msg[i];
    }
    msg[totalLen - 1] = checksum;
}

uint16_t Xbus::createRawSpiMessage(uint8_t* dest, const uint8_t* msg) {
    uint16_t len = getPayloadLength(msg);
    uint16_t totalLen = (msg[3] == XBUS_EXTENDED_LENGTH) ? len + 7 : len + 5;
    
    dest[0] = XBUS_CONTROL_PIPE;
    dest[1] = 0;
    dest[2] = 0;
    dest[3] = 0;
    
    uint8_t checksum = 0;
    checksum -= XBUS_MASTERDEVICE;
    
    dest[4] = msg[2]; // MID
    checksum -= dest[4];
    
    uint16_t idx = 5;
    if (len < XBUS_EXTENDED_LENGTH) {
        dest[idx++] = len;
        checksum -= len;
    } else {
        dest[idx++] = XBUS_EXTENDED_LENGTH;
        checksum -= XBUS_EXTENDED_LENGTH;
        dest[idx++] = len >> 8;
        checksum -= (len >> 8);
        dest[idx++] = len & 0xFF;
        checksum -= (len & 0xFF);
    }
    
    const uint8_t* payload = getPayload(msg);
    for (uint16_t i = 0; i < len; i++) {
        dest[idx++] = payload[i];
        checksum -= payload[i];
    }
    
    dest[idx++] = checksum;
    return idx;
}

void Xbus::spiTransfer(uint8_t opcode, uint8_t* data, uint16_t len, 
                       bool isRead, uint8_t csPin) {
    digitalWrite(csPin, LOW);
    delayMicroseconds(4);
    
    uint8_t header[4] = {opcode, 0, 0, 0};
    SPI.transfer(header, 4);
    
    if (isRead) {
        for (uint16_t i = 0; i < len; i++) {
            data[i] = SPI.transfer(0x00);
        }
    } else {
        SPI.transfer(data, len);
    }
    
    delayMicroseconds(4);
    digitalWrite(csPin, HIGH);
}

void Xbus::readPipeStatus(uint16_t& notifSize, uint16_t& measSize, 
                         uint8_t csPin) {
    uint8_t status[4];
    spiTransfer(XBUS_PIPE_STATUS, status, 4, true, csPin);
    
    notifSize = status[0] | (status[1] << 8);
    measSize = status[2] | (status[3] << 8);
}

void Xbus::readPipe(uint8_t* buffer, uint16_t size, uint8_t pipe, 
                   uint8_t csPin) {
    spiTransfer(pipe, buffer, size, true, csPin);
}

float Xbus::readFloat(const uint8_t* data, uint16_t& idx) {
    union {
        uint32_t i;
        float f;
    } u;
    
    u.i = ((uint32_t)data[idx] << 24) | 
          ((uint32_t)data[idx + 1] << 16) | 
          ((uint32_t)data[idx + 2] << 8) | 
          data[idx + 3];
    idx += 4;
    return u.f;
}

bool Xbus::parseMTData2Euler(const uint8_t* msg, float& roll, 
                            float& pitch, float& yaw) {
    if (getMessageId(msg) != XMID_MtData2) return false;
    
    const uint8_t* payload = getPayload(msg);
    uint16_t dataId = (payload[0] << 8) | payload[1];
    uint8_t dataSize = payload[2];
    
    if (dataId == 0x2030 && dataSize == 12) {
        uint16_t idx = 3;
        roll = readFloat(payload, idx);
        pitch = readFloat(payload, idx);
        yaw = readFloat(payload, idx);
        return true;
    }
    return false;
}

bool Xbus::parseProductCode(const uint8_t* msg, char* productCode, uint8_t maxLen) {
    if (getMessageId(msg) != XMID_ProductCode) return false;
    
    const uint8_t* payload = getPayload(msg);
    uint16_t payloadLen = getPayloadLength(msg);
    
    // Product code is a null-terminated string in the payload
    uint8_t copyLen = (payloadLen < maxLen - 1) ? payloadLen : maxLen - 1;
    
    for (uint8_t i = 0; i < copyLen; i++) {
        productCode[i] = payload[i];
    }
    productCode[copyLen] = '\0';
    
    return true;
}