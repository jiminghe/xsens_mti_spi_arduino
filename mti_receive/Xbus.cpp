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

// Data reading helper functions
uint8_t Xbus::readUint8(const uint8_t* data, uint16_t& idx) {
    return data[idx++];
}

uint16_t Xbus::readUint16(const uint8_t* data, uint16_t& idx) {
    uint16_t value = (data[idx] << 8) | data[idx + 1];
    idx += 2;
    return value;
}

uint32_t Xbus::readUint32(const uint8_t* data, uint16_t& idx) {
    uint32_t value = ((uint32_t)data[idx] << 24) |
                     ((uint32_t)data[idx + 1] << 16) |
                     ((uint32_t)data[idx + 2] << 8) |
                     data[idx + 3];
    idx += 4;
    return value;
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

//Note: in Arduino UNO, double is the same as float (32-bit), but Arduino Due supports 64-bit double
double Xbus::readFp1632(const uint8_t* data, uint16_t& idx) {
    // FP16.32 format: 32-bit fractional part followed by 16-bit integer part
    uint32_t fractionalPart = readUint32(data, idx);
    uint16_t integerPartUnsigned = readUint16(data, idx);
    int16_t integerPart = static_cast<int16_t>(integerPartUnsigned);
    
    // Combine into 48-bit signed value and convert to double
    int64_t fixedPointValue = (static_cast<int64_t>(integerPart) << 32) | 
                              (static_cast<int64_t>(fractionalPart) & 0xFFFFFFFF);
    
    // Convert from fixed point to double: divide by 2^32
    double result = static_cast<double>(fixedPointValue) / 4294967296.0;
    
    return result;
}

// Comprehensive MTData2 parser
bool Xbus::parseMTData2(const uint8_t* msg, SensorData& sensorData) {
    if (!checkPreamble(msg)) {
        return false;
    }
    
    if (getMessageId(msg) != XMID_MtData2) {
        return false;
    }

    #ifdef DEBUG
        debugPrintMessage(msg);
    #endif
        
    // Reset sensor data
    sensorData = SensorData();
    
    uint16_t payloadLength = getPayloadLength(msg);
    const uint8_t* payload = getPayload(msg);
    
    uint16_t index = 0;
    
    // Parse all data items in the payload
    while (index < payloadLength) {
        if (index + 3 > payloadLength) {
            break; // Not enough bytes for XDI and size
        }
        
        uint16_t xdi = readUint16(payload, index);
        uint8_t size = readUint8(payload, index);
        
        if (index + size > payloadLength) {
            #ifdef DEBUG
            Serial.println(F("  ERROR: Not enough bytes for data"));
            #endif
            break; // Not enough bytes for the data
        }
        
        switch (xdi) {
            case XDI::PACKET_COUNTER:
                if (size == 2) {
                    sensorData.packetCounter = readUint16(payload, index);
                    sensorData.hasPacketCounter = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::SAMPLE_TIME_FINE:
                if (size == 4) {
                    sensorData.sampleTimeFine = readUint32(payload, index);
                    sensorData.hasSampleTimeFine = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::STATUS_WORD:
                if (size == 4) {
                    sensorData.statusWord = readUint32(payload, index);
                    sensorData.hasStatusWord = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::EULER_ANGLES:
                if (size == 12) {
                    sensorData.eulerAngles.roll = readFloat(payload, index);
                    sensorData.eulerAngles.pitch = readFloat(payload, index);
                    sensorData.eulerAngles.yaw = readFloat(payload, index);
                    sensorData.hasEulerAngles = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::QUATERNION:
                if (size == 16) {
                    sensorData.quaternion.q0 = readFloat(payload, index);
                    sensorData.quaternion.q1 = readFloat(payload, index);
                    sensorData.quaternion.q2 = readFloat(payload, index);
                    sensorData.quaternion.q3 = readFloat(payload, index);
                    sensorData.hasQuaternion = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::ACCELERATION:
                if (size == 12) {
                    sensorData.acceleration.accX = readFloat(payload, index);
                    sensorData.acceleration.accY = readFloat(payload, index);
                    sensorData.acceleration.accZ = readFloat(payload, index);
                    sensorData.hasAcceleration = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::RATE_OF_TURN:
                if (size == 12) {
                    sensorData.rateOfTurn.gyrX = readFloat(payload, index);
                    sensorData.rateOfTurn.gyrY = readFloat(payload, index);
                    sensorData.rateOfTurn.gyrZ = readFloat(payload, index);
                    sensorData.hasRateOfTurn = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::MAGNETIC_FIELD:
                if (size == 12) {
                    sensorData.magneticField.magX = readFloat(payload, index);
                    sensorData.magneticField.magY = readFloat(payload, index);
                    sensorData.magneticField.magZ = readFloat(payload, index);
                    sensorData.hasMagneticField = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::LAT_LON:
                if (size == 12) {
                    sensorData.latLon.latitude = readFp1632(payload, index);
                    sensorData.latLon.longitude = readFp1632(payload, index);
                    sensorData.hasLatLon = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::ALTITUDE_ELLIPSOID:
                if (size == 6) {
                    sensorData.altitudeEllipsoid = readFp1632(payload, index);
                    sensorData.hasAltitudeEllipsoid = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::VELOCITY_XYZ:
                if (size == 18) {
                    sensorData.velocityXYZ.velX = readFp1632(payload, index);
                    sensorData.velocityXYZ.velY = readFp1632(payload, index);
                    sensorData.velocityXYZ.velZ = readFp1632(payload, index);
                    sensorData.hasVelocityXYZ = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::UTC_TIME:
                if (size == 12) {
                    sensorData.utcTime.nanoseconds = readUint32(payload, index);
                    sensorData.utcTime.year = readUint16(payload, index);
                    sensorData.utcTime.month = readUint8(payload, index);
                    sensorData.utcTime.day = readUint8(payload, index);
                    sensorData.utcTime.hour = readUint8(payload, index);
                    sensorData.utcTime.minute = readUint8(payload, index);
                    sensorData.utcTime.second = readUint8(payload, index);
                    sensorData.utcTime.flags = readUint8(payload, index);
                    sensorData.hasUtcTime = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::TEMPERATURE:
                if (size == 4) {
                    sensorData.temperature = readFloat(payload, index);
                    sensorData.hasTemperature = true;
                } else {
                    index += size;
                }
                break;
                
            case XDI::BAROMETRIC_PRESSURE:
                if (size == 4) {
                    sensorData.barometricPressure = readUint32(payload, index);
                    sensorData.hasBarometricPressure = true;
                } else {
                    index += size;
                }
                break;
                
            default:
                // Unknown XDI, skip it
                #ifdef DEBUG
                Serial.println(F("  Unknown XDI, skipping"));
                #endif
                index += size;
                break;
        }
    }
    
    return true;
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


void Xbus::debugPrintMessage(const uint8_t* msg) {
    #ifdef DEBUG
    if (!checkPreamble(msg)) {
        Serial.println(F("DEBUG: Invalid preamble"));
        return;
    }
    
    uint16_t totalLen = (msg[3] == XBUS_EXTENDED_LENGTH) ? 
                        getPayloadLength(msg) + 7 : 
                        getPayloadLength(msg) + 5;
    
    Serial.print(F("DEBUG MSG: "));
    for (uint16_t i = 0; i < totalLen; i++) {
        if (msg[i] < 0x10) Serial.print('0');
        Serial.print(msg[i], HEX);
        Serial.print(' ');
    }
    Serial.println();
    
    Serial.print(F("  MID: 0x"));
    Serial.print(getMessageId(msg), HEX);
    Serial.print(F(" PayloadLen: "));
    Serial.println(getPayloadLength(msg));
    #endif
}