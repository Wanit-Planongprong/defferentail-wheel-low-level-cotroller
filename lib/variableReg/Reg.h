#pragma once
#include <Arduino.h>
#include <QNEthernet.h>

// Robot info
#define WHEEL_DISTANCE  0.49 //0.245
#define WHEEL_CIRCUMFERENCE 0.5187
#define MAX_RPM 50

// Leds 
#define LED_PIN 14
#define NUM_LED 144
#define LED_TYPE    WS2812B     // Your LED chipset (e.g., WS2812B, APA102)
#define COLOR_ORDER GRB         // Color order for your specific strip
#define BRIGHTNESS  64          // Default brightness (0-255)
/**
 * @brief RS485 Serial port wiring to Sereil2 pin 7->Rx, 8-> Tx
 */
#define RS485_SERIAL_PORT Serial2
/**
 * @brief MP3 Module port wiring to Serial7 pin 28->Tx, 29->Rx
 */
#define MP3_SERIAL_PORT Serial7

#define ZLAC8015D_CAN_SPEED 1000000UL
#define ZLAC8015D_ACCEL 100UL
#define ZLAC8015D_DECEL 100UL
#define ZLAC8015D_NODE_ID 1U


// Constants
const uint8_t SYSTEM_IO_DEVICE[] = { 0x01, 0x02 };
enum class MsgType
{
    CMD_VEL,
    SETUP,
    DEVICE_ID,
    LED_STATE,
    SOUND_STATE,
    MOTOR_CONTROL,
    UPDATE,
    UNKNOWN
};

struct Odom{
    float x, y, theta, q_z, q_w, lx, az;
};

namespace InitalizationState
{
    inline String module_name = "uninitialized";
    inline bool state = false;

    inline void set(bool s, String name){
        noInterrupts();
        state = s;
        module_name = name;
        interrupts();
    }
    inline bool get(){
        noInterrupts();
        bool copy = state;
        interrupts();
        return copy;
    }
}

namespace BatteryState{
    struct State {
        float voltage = 0.0;
        float current = 0.0;
        float power = 0.0;
        float percentage = 0.0; 
    };

    inline State _state;
    inline void set(float voltage, float current, float power, float percentage){
        noInterrupts();
        _state.voltage = voltage;
        _state.current = current;
        _state.power = power;
        _state.percentage = percentage;
        interrupts()
    }

    inline State get(){
        noInterrupts();
        State copy = _state;
        interrupts();
        return copy;
    }
}

namespace MotorStatus
{
    struct Data {
        uint16_t status_word  = 0;
        int32_t  vel_left     = 0;
        int32_t  vel_right    = 0;
        float  torque_left  = 0;
        float  torque_right = 0;
        float  temp_left    = 0;
        float  temp_right   = 0;
        float  temp_drive   = 0;
        uint32_t error_code   = 0;
    };

    inline Data _data;

    inline void set(uint16_t sw, int32_t vL, int32_t vR,
                     float tqL, float tqR,
                     float tempL, float tempR, float tempDrive,
                     uint32_t err) {
        noInterrupts();
        _data.status_word  = sw;
        _data.vel_left      = vL;
        _data.vel_right     = vR;
        _data.torque_left   = tqL;
        _data.torque_right  = tqR;
        _data.temp_left     = tempL;
        _data.temp_right    = tempR;
        _data.temp_drive    = tempDrive;
        _data.error_code    = err;
        interrupts();
    }

    inline Data get() {
        noInterrupts();
        Data copy = _data;
        interrupts();
        return copy;
    }
}

#pragma region Modbus device address
namespace DeviceAddressState
{
    constexpr uint8_t kMaxDeviceAddresses = 16;
    inline uint8_t deviceAddresses[kMaxDeviceAddresses] = {0};
    inline uint8_t deviceAddressCount = 0;

    inline void set(uint8_t address) {
        noInterrupts();
        if (deviceAddressCount == 0) {
            deviceAddresses[0] = address;
            deviceAddressCount = 1;
        } else {
            deviceAddresses[deviceAddressCount - 1] = address;
        }
        interrupts();
    }

    inline void add(uint8_t address) {
        noInterrupts();
        if (deviceAddressCount < kMaxDeviceAddresses) {
            deviceAddresses[deviceAddressCount++] = address;
        }
        interrupts();
    }

    inline bool contains(uint8_t address) {
        noInterrupts();
        bool found = false;
        for (uint8_t i = 0; i < deviceAddressCount; ++i) {
            if (deviceAddresses[i] == address) {
                found = true;
                break;
            }
        }
        interrupts();
        return found;
    }

    inline void addUnique(uint8_t address) {
        if (!contains(address)) {
            add(address);
        }
    }

    inline void clear() {
        noInterrupts();
        deviceAddressCount = 0;
        interrupts();
    }

    inline uint8_t get(uint8_t index) {
        noInterrupts();
        uint8_t copy = 0;
        if (index < deviceAddressCount) {
            copy = deviceAddresses[index];
        }
        interrupts();
        return copy;
    }

    inline uint8_t size() {
        noInterrupts();
        uint8_t copy = deviceAddressCount;
        interrupts();
        return copy;
    }

    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        uint8_t count = deviceAddressCount;
        uint8_t copy[kMaxDeviceAddresses];
        for (uint8_t i = 0; i < count; ++i) {
            copy[i] = deviceAddresses[i];
        }
        interrupts();

        int pos = snprintf(buf, len, "{\"device_addresses\":[");
        for (uint8_t i = 0; i < count && pos < (int)len; ++i) {
            pos += snprintf(buf + pos, len - pos, "%u%s", copy[i], (i + 1 < count) ? "," : "");
        }
        if (pos < (int)len) {
            snprintf(buf + pos, len - pos, "]}");
        }
        return buf;
    }
}
#pragma endregion




#pragma region Command Velocities registrator
struct Velocities
{
    float linear_x;
    float angular_z;
};
namespace CommandVel // Store the latest received cmd_vel, to be read by kinematics task
{
    inline Velocities cmd_vel;

    inline void set(float lx, float az){
        noInterrupts();
        cmd_vel.linear_x = lx;
        cmd_vel.angular_z = az;
        interrupts();
    }

    inline Velocities get(){
        noInterrupts();
        Velocities copy = cmd_vel;
        interrupts();
        return copy;
    }    

} // namespace CmdState


namespace VelocitiesFeedback // Store the latest velocity feedback calculated by kinematics, to be sent back to client
{
    inline Velocities velocities;
    /**
     * @param linear: linear velocity in m/s
     * @param angular: angular velocity in rad/s
     */
    inline void set(float linear, float angular){
        noInterrupts();
        velocities.linear_x = linear;
        velocities.angular_z = angular;
        interrupts();
    }

    inline Velocities get(){
        noInterrupts();
        Velocities copy = velocities;
        interrupts();
        return copy;
    }

    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        Velocities copy = velocities;
        snprintf(buf, len,
            "{\"vel_feedback\":{\"linear_x\":%.3f,\"angular_z\":%.3f}}",
            copy.linear_x, copy.angular_z);
        interrupts();
        return buf;
    }

} // namespace VelState
#pragma endregion




#pragma region Actual RPM and kinematics RPM registrator

struct rpm
{
    int32_t motor_left = 0;
    int32_t motor_right = 0;
};

namespace MotorRpm // Store the actual RPM read from encoders, to be used by kinematics for feedback control
{
    inline rpm motor_rpm;

    inline void set(int32_t left, int32_t right){
        noInterrupts();
        motor_rpm.motor_left = left;
        motor_rpm.motor_right = right;
        interrupts();
    }

    inline rpm get(){
        noInterrupts();
        rpm copy = motor_rpm;
        interrupts();
        return copy;
    }

    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        rpm copy = motor_rpm;
        interrupts();
        snprintf(buf, len,
            "{\"motor_rpm\":{\"left\":%ld,\"right\":%ld}}",
            copy.motor_left, copy.motor_right);
        return buf;
    }

} // namespace MotorRpm

namespace RPM // Store the target RPM calculated by kinematics, to be read by motor control task
{
    inline rpm krpm;

    inline void set(float left, float right){
        noInterrupts();
        krpm.motor_left = left;
        krpm.motor_right = right;
        interrupts();
    }

    inline rpm get(){
        noInterrupts();
        rpm copy = krpm;
        interrupts();
        return copy;
    }

    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        rpm copy = krpm;
        snprintf(buf, len,
            "{\"rpm\":{\"left\":%ld,\"right\":%ld}}",
            copy.motor_left, copy.motor_right);
        interrupts();
        return buf;
    }

} // namespace RPM
#pragma endregion




#pragma region Robot Description registrator
struct Robot
{
    float wheel_distance = WHEEL_DISTANCE;
    float wheel_circumference = WHEEL_CIRCUMFERENCE;
    uint32_t max_rpm = MAX_RPM;
};
namespace RobotInformation // Store robot-specific information that can be used across tasks, such as wheel distance, circumference, and max RPM
{
    /**
     * RobotInformation is a namespace that holds the robot-specific parameters such as wheel distance, circumference, and max RPM.
     * This allows us to set these parameters at runtime (e.g., from a config file or calibration routine) and have them accessible across different tasks without hardcoding them in multiple places.
     * The kinematics task can read these parameters when calculating the target RPM, and if needed, we can also
     * implement a mechanism to update these parameters on the fly (e.g., if we change the robot's configuration) without needing to recompile the code.
     * @param wheel_distance: distance between the two wheels in cm
     * @param wheel_circumference: circumference of the wheels in cm
     * @param max_rpm: maximum RPM of the motors
     */
    inline Robot robot;

    inline void set(float wheel_distance, float wheel_circumference, uint32_t max_rpm){
        noInterrupts();
        robot.wheel_distance = wheel_distance;
        robot.wheel_circumference = wheel_circumference;
        robot.max_rpm = max_rpm;
        interrupts();
    }

    inline Robot get(){
        noInterrupts();
        Robot copy = robot;
        interrupts();
        return copy;
    }
    
    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        Robot copy = robot;
        interrupts();
        snprintf(buf, len,
            "{\"robot_info\":{\"wheel_distance\":%.3f,\"wheel_circumference\":%.4f,\"max_rpm\":%lu}}",
            copy.wheel_distance, copy.wheel_circumference, (unsigned long)copy.max_rpm);
        return buf;
    }
    
} // namespace RobotInformation

#pragma endregion 




#pragma region Network config registrator
struct Networkconfig
{
    IPAddress localIP;
    IPAddress mask;
    IPAddress gatewayIP;

};
namespace NetworkConfigState // Store the network configuration received from client, such as local IP, mask, and gateway, to be used by network initialization task
{
    inline Networkconfig config;

    inline void set(IPAddress localIP, IPAddress mask, IPAddress gatewayIP){
        noInterrupts();
        config.localIP = localIP;
        config.mask = mask;
        config.gatewayIP = gatewayIP;


        interrupts();
    }

    inline Networkconfig get(){
        noInterrupts();
        Networkconfig copy = config;
        interrupts();
        return copy;
    }

    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        Networkconfig copy = config;
        interrupts();
        snprintf(buf, len,
            "{\"network_config\":{\"local_ip\":\"%u.%u.%u.%u\",\"mask\":\"%u.%u.%u.%u\",\"gateway_ip\":\"%u.%u.%u.%u\"}}",
            copy.localIP[0], copy.localIP[1], copy.localIP[2], copy.localIP[3],
            copy.mask[0], copy.mask[1], copy.mask[2], copy.mask[3],
            copy.gatewayIP[0], copy.gatewayIP[1], copy.gatewayIP[2], copy.gatewayIP[3]);
        return buf;
    }
    
} // namespace NetworkConfigState
#pragma endregion




#pragma region Bus io registrator
struct BusIO
{
    uint8_t deviceAddress;
    uint16_t allOutputStatus;
    uint16_t allInputStatus;
};

namespace BusIOState // Store the current status of the Modbus I/O bus, such as device address and input/output status, to be used by Modbus communication task
{
    inline BusIO io;

    inline void set(uint8_t deviceAddress, uint16_t allOutputStatus, uint16_t allInputStatus){
        noInterrupts();
        io.deviceAddress = deviceAddress;
        io.allOutputStatus = allOutputStatus;
        io.allInputStatus = allInputStatus;
        interrupts();
    }

    inline BusIO get(){
        noInterrupts();
        BusIO copy = io;
        interrupts();
        return copy;
    }

    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        BusIO copy = io;
        interrupts();
        snprintf(buf, len,
            "{\"bus_io\":{\"device_address\":%u,\"all_output_status\":%u,\"all_input_status\":%u}}",
            (unsigned int)copy.deviceAddress, (unsigned int)copy.allOutputStatus, (unsigned int)copy.allInputStatus);
        return buf;
    }
    
} // namespace BusIOState
#pragma endregion




#pragma region UDP Json package
namespace AllState
{
    inline const char* toJson(char* buf, size_t len) {
        noInterrupts();
        Velocities velCopy    = VelocitiesFeedback::get();
        // Networkconfig netCopy = NetworkConfigState::get();
        BusIO busCopy         = BusIOState::get();
        // Robot robotCopy       = RobotInformation::get();
        interrupts();

        snprintf(buf, len,
            "{"
            "\"vel_feedback\":{\"linear_x\":%.3f,\"angular_z\":%.3f},"
            // "\"robot_info\":{\"wheel_distance\":%.3f,\"wheel_circumference\":%.4f,\"max_rpm\":%d},"
            // "\"network_config\":{\"local_ip\":\"%u.%u.%u.%u\",\"mask\":\"%u.%u.%u.%u\",\"gateway_ip\":\"%u.%u.%u.%u\"},"
            "\"bus_io\":{\"bus_addr\":%u,\"all_output_status\":%u,\"all_input_status\":%u}"
            "}",
            velCopy.linear_x, velCopy.angular_z,
            // robotCopy.wheel_distance, robotCopy.wheel_circumference, (int)robotCopy.max_rpm,
            // netCopy.localIP[0],   netCopy.localIP[1],   netCopy.localIP[2],   netCopy.localIP[3],
            // netCopy.mask[0],      netCopy.mask[1],      netCopy.mask[2],      netCopy.mask[3],
            // netCopy.gatewayIP[0], netCopy.gatewayIP[1], netCopy.gatewayIP[2], netCopy.gatewayIP[3],
            (unsigned int)busCopy.deviceAddress,
            (unsigned int)busCopy.allOutputStatus,
            (unsigned int)busCopy.allInputStatus
        );

        return buf;
    }
}
#pragma endregion




#pragma region Joy utilities
namespace Joy_Active
{
    inline bool joy_active = false;
    inline void set(bool _joy_active){
        noInterrupts();
        joy_active = _joy_active;
        interrupts()
    }
    inline bool get(){
        noInterrupts()
        bool copy = joy_active;
        interrupts();
        return copy;
    }
}
#pragma endregion