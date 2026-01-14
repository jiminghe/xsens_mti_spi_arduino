#ifndef XBUS_H
#define XBUS_H

#include <Arduino.h>
// #define DEBUG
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

// XDI (Xsens Data Identifier) constants
enum XDI : uint16_t {
    PACKET_COUNTER = 0x1020,
    SAMPLE_TIME_FINE = 0x1060,
    EULER_ANGLES = 0x2030,
    STATUS_WORD = 0xE020,
    LAT_LON = 0x5042,
    ALTITUDE_ELLIPSOID = 0x5022,
    VELOCITY_XYZ = 0xD012,
    QUATERNION = 0x2010,
    ACCELERATION = 0x4020,
    RATE_OF_TURN = 0x8020,
    MAGNETIC_FIELD = 0xC020,
    UTC_TIME = 0x1010,
    BAROMETRIC_PRESSURE = 0x3010,
    TEMPERATURE = 0x0810,
    GNSSPVTDATA = 0x7010
};

// Data structures for sensor data
struct EulerAngles {
    float roll;
    float pitch;
    float yaw;
};

struct Quaternion {
    float q0;
    float q1;
    float q2;
    float q3;
};

struct Acceleration {
    float accX;
    float accY;
    float accZ;
};

struct RateOfTurn {
    float gyrX;
    float gyrY;
    float gyrZ;
};

struct MagneticField {
    float magX;
    float magY;
    float magZ;
};

struct LatLon {
    double latitude;
    double longitude;
};

struct VelocityXYZ {
    double velX;
    double velY;
    double velZ;
};

struct UtcTime {
    uint32_t nanoseconds;
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t flags;
};

// Main sensor data structure
struct SensorData {
    // Packet info
    uint16_t packetCounter;
    uint32_t sampleTimeFine;
    uint32_t statusWord;
    
    // Orientation
    EulerAngles eulerAngles;
    Quaternion quaternion;
    
    // Linear motion
    Acceleration acceleration;
    VelocityXYZ velocityXYZ;
    
    // Angular motion
    RateOfTurn rateOfTurn;
    
    // Magnetic
    MagneticField magneticField;
    
    // Position
    LatLon latLon;
    double altitudeEllipsoid;
    
    // Time
    UtcTime utcTime;
    
    // Environmental
    float temperature;
    uint32_t barometricPressure;
    
    // Flags indicating which data is present
    bool hasPacketCounter;
    bool hasSampleTimeFine;
    bool hasStatusWord;
    bool hasEulerAngles;
    bool hasQuaternion;
    bool hasAcceleration;
    bool hasVelocityXYZ;
    bool hasRateOfTurn;
    bool hasMagneticField;
    bool hasLatLon;
    bool hasAltitudeEllipsoid;
    bool hasUtcTime;
    bool hasTemperature;
    bool hasBarometricPressure;
    
    // Constructor to initialize all flags to false
    SensorData() : 
        packetCounter(0), sampleTimeFine(0), statusWord(0),
        altitudeEllipsoid(0), temperature(0), barometricPressure(0),
        hasPacketCounter(false), hasSampleTimeFine(false), hasStatusWord(false),
        hasEulerAngles(false), hasQuaternion(false), hasAcceleration(false),
        hasVelocityXYZ(false), hasRateOfTurn(false), hasMagneticField(false),
        hasLatLon(false), hasAltitudeEllipsoid(false), hasUtcTime(false),
        hasTemperature(false), hasBarometricPressure(false) {}
};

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
    
    // MTData2 parsing - new comprehensive version
    static bool parseMTData2(const uint8_t* msg, SensorData& sensorData);
    
    // Product code parsing
    static bool parseProductCode(const uint8_t* msg, char* productCode, uint8_t maxLen);

    // Debug printing
    static void debugPrintMessage(const uint8_t* msg);
    
private:
    static void spiTransfer(uint8_t opcode, uint8_t* data, uint16_t len, 
                           bool isRead, uint8_t csPin);
    static uint8_t* getPayloadPtr(uint8_t* msg);
    
    // Data reading helpers
    static uint8_t readUint8(const uint8_t* data, uint16_t& idx);
    static uint16_t readUint16(const uint8_t* data, uint16_t& idx);
    static uint32_t readUint32(const uint8_t* data, uint16_t& idx);
    static float readFloat(const uint8_t* data, uint16_t& idx);
    static double readFp1632(const uint8_t* data, uint16_t& idx);
};

#endif