#ifndef XBUS_H
#define XBUS_H

#include <Arduino.h>

// Xbus constants
#define XBUS_PREAMBLE           0xFA
#define XBUS_MASTERDEVICE       0xFF
#define XBUS_EXTENDED_LENGTH    0xFF

// MTSSP opcodes
#define XBUS_CONTROL_PIPE       0x03
#define XBUS_PIPE_STATUS        0x04
#define XBUS_NOTIFICATION_PIPE  0x05
#define XBUS_MEASUREMENT_PIPE   0x06

// Message IDs
#define XMID_Wakeup             0x3E
#define XMID_WakeupAck          0x3F
#define XMID_ReqDid             0x00
#define XMID_DeviceId           0x01
#define XMID_GotoConfig         0x30
#define XMID_GotoConfigAck      0x31
#define XMID_GotoMeasurement    0x10
#define XMID_GotoMeasurementAck 0x11
#define XMID_MtData2            0x36
#define XMID_SetOutputConfig    0xC0
#define XMID_OutputConfig       0xC1
#define XMID_ReqFirmwareRevision 0x12
#define XMID_FirmwareRevision   0x13
#define XMID_Reset              0x40
#define XMID_ResetAck           0x41
#define XMID_ReqProductCode     0x1C
#define XMID_ProductCode        0x1D
#define XMID_SetNoRotation      0x22
#define XMID_SetNoRotationAck   0x23

class Xbus {
public:
    // Message parsing
    static bool checkPreamble(const uint8_t* msg);
    static uint8_t getMessageId(const uint8_t* msg);
    static uint16_t getPayloadLength(const uint8_t* msg);
    static const uint8_t* getPayload(const uint8_t* msg);
    
    // Message creation
    static void createMessage(uint8_t* buffer, uint8_t mid, uint16_t len);
    static void insertChecksum(uint8_t* msg);
    
    // SPI raw message formatting
    static uint16_t createRawSpiMessage(uint8_t* dest, const uint8_t* msg);
    
    // Pipe operations
    static void readPipeStatus(uint16_t& notifSize, uint16_t& measSize, 
                              uint8_t csPin);
    static void readPipe(uint8_t* buffer, uint16_t size, uint8_t pipe, 
                        uint8_t csPin);
    
    // MTData2 parsing
    static bool parseMTData2Euler(const uint8_t* msg, float& roll, 
                                 float& pitch, float& yaw);
    
    // Product code parsing
    static bool parseProductCode(const uint8_t* msg, char* productCode, uint8_t maxLen);

private:
    static void spiTransfer(uint8_t opcode, uint8_t* data, uint16_t len, 
                           bool isRead, uint8_t csPin);
    static uint8_t* getPayloadPtr(uint8_t* msg);
    static float readFloat(const uint8_t* data, uint16_t& idx);
};

#endif